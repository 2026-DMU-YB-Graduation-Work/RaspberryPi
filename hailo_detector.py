"""HailoRT 4.23 COCO YOLOv8 detector, used only by the video worker.

No device is allocated at import/model validation time. The single calling
worker owns the VDevice and releases it on inference failure or shutdown.
"""
from contextlib import ExitStack
import math
from pathlib import Path


def letterbox_geometry(width, height, size=640):
    if min(width, height, size) <= 0:
        raise ValueError("Image dimensions must be positive")
    scale = min(size / width, size / height)
    resized_w = max(1, round(width * scale))
    resized_h = max(1, round(height * scale))
    return resized_w, resized_h, (size - resized_w) // 2, (size - resized_h) // 2


def person_boxes(classes, width, height, confidence):
    """Map normalized yxyx NMS boxes from centered 640 RGB input to camera pixels."""
    if len(classes) != 80:
        raise ValueError(f"Expected 80 COCO classes, got {len(classes)}")
    resized_w, resized_h, left, top = letterbox_geometry(width, height)
    boxes = []
    for row in classes[0]:
        if len(row) != 5:
            raise ValueError("Expected NMS row [ymin, xmin, ymax, xmax, score]")
        ymin, xmin, ymax, xmax, score = map(float, row)
        if not all(math.isfinite(v) for v in (ymin, xmin, ymax, xmax, score)):
            raise ValueError("Non-finite NMS output")
        if not 0 <= score <= 1:
            raise ValueError("NMS confidence outside [0, 1]")
        if score < confidence:
            continue
        x1 = max(0.0, min(width - 1.0, (xmin * 640 - left) * width / resized_w))
        x2 = max(0.0, min(width - 1.0, (xmax * 640 - left) * width / resized_w))
        y1 = max(0.0, min(height - 1.0, (ymin * 640 - top) * height / resized_h))
        y2 = max(0.0, min(height - 1.0, (ymax * 640 - top) * height / resized_h))
        if x2 > x1 and y2 > y1:
            box = (round(x1), round(y1), round(x2), round(y2), score)
            if box[2] > box[0] and box[3] > box[1]:
                boxes.append(box)
    return boxes


class HailoDetector:
    """RGB UINT8 640x640, COCO-80 HAILO_NMS_BY_CLASS; no CPU fallback.

    HEF labels are not embedded in the output metadata. Use the packaged
    yolov8s_h8.hef with standard COCO order (person=0), not a custom 80-class model.
    """

    def __init__(self, model_path):
        path = Path(model_path)
        if not path.is_file() or path.suffix.lower() != ".hef":
            raise ValueError(f"Hailo requires a local .hef file: {path}")
        # Optional system packages: the CPU backend does not import these.
        import cv2
        import numpy as np
        import hailo_platform as hp

        self.cv2 = cv2
        self.np = np
        self.hp = hp
        self._resources = None
        self._pipeline = None
        self.hef = hp.HEF(str(path))
        inputs = self.hef.get_input_vstream_infos()
        outputs = self.hef.get_output_vstream_infos()
        if (len(inputs) != 1 or tuple(inputs[0].shape) != (640, 640, 3)
                or inputs[0].format.order != hp.FormatOrder.NHWC
                or inputs[0].format.type != hp.FormatType.UINT8):
            raise ValueError("Hailo model must have one UINT8 NHWC 640x640x3 input")
        if (len(outputs) != 1
                or outputs[0].format.order != hp.FormatOrder.HAILO_NMS_BY_CLASS
                or outputs[0].nms_shape.number_of_classes != 80):
            raise ValueError("Hailo model must have one COCO-80 NMS-by-class output")
        self.input_name = inputs[0].name
        self.output_name = outputs[0].name

    def _open(self):
        if self._pipeline is not None:
            return
        hp = self.hp
        with ExitStack() as resources:
            params = hp.VDevice.create_params()
            params.scheduling_algorithm = hp.HailoSchedulingAlgorithm.NONE
            device = resources.enter_context(hp.VDevice(params))
            config = hp.ConfigureParams.create_from_hef(
                self.hef, interface=hp.HailoStreamInterface.PCIe)
            groups = device.configure(self.hef, config)
            if len(groups) != 1:
                raise ValueError("Expected a single Hailo network group")
            group = groups[0]
            inputs = hp.InputVStreamParams.make(
                group, format_type=hp.FormatType.UINT8, timeout_ms=2000)
            outputs = hp.OutputVStreamParams.make(
                group, format_type=hp.FormatType.FLOAT32, timeout_ms=2000)
            pipeline = resources.enter_context(hp.InferVStreams(
                group, inputs, outputs, tf_nms_format=False))
            resources.enter_context(group.activate(group.create_params()))
            self._resources = resources.pop_all()
            self._pipeline = pipeline

    def close(self):
        resources = self._resources
        self._resources = None
        self._pipeline = None
        if resources is not None:
            resources.close()

    def infer(self, frame, *, confidence):
        """Return annotated BGR frame and original-pixel (x1,y1,x2,y2,score) boxes."""
        cv2, np = self.cv2, self.np
        if not 0.2 <= confidence <= 1:
            raise ValueError("Hailo confidence must be in [0.2, 1] for this HEF")
        if frame.dtype != np.uint8 or frame.ndim != 3 or frame.shape[2] != 3:
            raise ValueError("Hailo camera input must be a UINT8 BGR image")
        height, width = frame.shape[:2]
        rw, rh, left, top = letterbox_geometry(width, height)
        rgb = cv2.cvtColor(cv2.resize(frame, (rw, rh)), cv2.COLOR_BGR2RGB)
        tensor = np.full((1, 640, 640, 3), 114, dtype=np.uint8)
        tensor[0, top:top + rh, left:left + rw] = rgb
        try:
            self._open()
            result = self._pipeline.infer({self.input_name: tensor})
            batch = result[self.output_name]
            if len(batch) != 1:
                raise ValueError("Expected Hailo NMS batch size 1")
            people = person_boxes(batch[0], width, height, confidence)
        except Exception:
            # A failed runtime must not keep a device/stream alive on retry.
            self.close()
            raise
        annotated = frame.copy()
        for x1, y1, x2, y2, score in people:
            cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(annotated, f"person {score:.2f}", (x1, max(15, y1 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        return annotated, people

