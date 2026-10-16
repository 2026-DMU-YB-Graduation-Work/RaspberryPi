#!/usr/bin/env python3
"""Headless COCO YOLOv8 Hailo-8 camera check; no app/serial/MQTT imports.

Uses HailoRT 4.23 InferVStreams with tf_nms_format=False (batch/class/boxes).
The packaged yolov8s_h8.hef has 80 classes; class 0 is person.
"""
import argparse
from datetime import datetime
import math
from pathlib import Path
import time


from hailo_detector import letterbox_geometry, person_boxes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hef", type=Path, default=Path("/usr/share/hailo-models/yolov8s_h8.hef"))
    parser.add_argument("--camera", default="/dev/video0")
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--confidence", type=float, default=0.5)
    parser.add_argument("--output", type=Path, help="New directory; must not already exist")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 300:
        parser.error("--seconds must be in (0, 300]")
    if not 0.2 <= args.confidence <= 1:
        parser.error("--confidence must be in [0.2, 1] (HEF threshold is 0.2)")
    if not args.hef.is_file():
        parser.error(f"HEF file not found: {args.hef}")

    import cv2
    import numpy as np
    from hailo_platform import (
        HEF, VDevice, HailoStreamInterface, ConfigureParams,
        InputVStreamParams, OutputVStreamParams, InferVStreams, FormatType,
        HailoSchedulingAlgorithm,
    )

    output_dir = args.output or Path("hailo-smoke-" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    output_dir.mkdir(parents=True, exist_ok=False)
    print(f"[Output] {output_dir.resolve()}", flush=True)

    def save(name, frame):
        if not cv2.imwrite(str(output_dir / name), frame):
            raise OSError(f"Could not save {name}")

    hef = HEF(str(args.hef))
    inputs, outputs = hef.get_input_vstream_infos(), hef.get_output_vstream_infos()
    if len(inputs) != 1 or tuple(inputs[0].shape) != (640, 640, 3):
        raise ValueError("Expected one 640x640x3 input")
    if len(outputs) != 1 or "nms" not in outputs[0].name.lower():
        raise ValueError("Expected one YOLO NMS output")
    print(f"[Model] {inputs[0].name} -> {outputs[0].name}", flush=True)
    params = VDevice.create_params()
    params.scheduling_algorithm = HailoSchedulingAlgorithm.NONE
    with VDevice(params) as device:
        config = ConfigureParams.create_from_hef(hef, interface=HailoStreamInterface.PCIe)
        groups = device.configure(hef, config)
        if len(groups) != 1:
            raise ValueError("Expected a single network group")
        group = groups[0]
        in_params = InputVStreamParams.make(group, format_type=FormatType.UINT8)
        out_params = OutputVStreamParams.make(group, format_type=FormatType.FLOAT32)
        with InferVStreams(group, in_params, out_params, tf_nms_format=False) as pipeline:
            with group.activate(group.create_params()):
                cap = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
                try:
                    if not cap.isOpened():
                        raise RuntimeError("Camera open failed; stop app.py and check --camera")
                    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    cap.set(cv2.CAP_PROP_FPS, 30)
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    start = time.monotonic()
                    last_report = start - 1
                    frames = detected_frames = 0
                    best_score = 0.0
                    while time.monotonic() - start < args.seconds:
                        tick = time.monotonic()
                        ok, frame = cap.read()
                        if not ok or frame is None:
                            raise RuntimeError("Camera read failed; check device/camera ownership")
                        height, width = frame.shape[:2]
                        rw, rh, left, top = letterbox_geometry(width, height)
                        rgb = cv2.cvtColor(cv2.resize(frame, (rw, rh)), cv2.COLOR_BGR2RGB)
                        tensor = np.full((1, 640, 640, 3), 114, dtype=np.uint8)
                        tensor[0, top:top + rh, left:left + rw] = rgb
                        infer_start = time.monotonic()
                        result = pipeline.infer({inputs[0].name: tensor})
                        infer_ms = (time.monotonic() - infer_start) * 1000
                        batch = result[outputs[0].name]
                        if len(batch) != 1:
                            raise ValueError("Expected NMS batch size 1")
                        boxes = person_boxes(batch[0], width, height, args.confidence)
                        frames += 1
                        detected_frames += bool(boxes)
                        for x1, y1, x2, y2, score in boxes:
                            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                            cv2.putText(frame, f"person {score:.2f}", (x1, max(15, y1 - 5)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                        score = max((box[4] for box in boxes), default=0.0)
                        if score > best_score:
                            best_score = score
                            save("best-person.jpg", frame)
                        now = time.monotonic()
                        if now - last_report >= 1:
                            save("latest.jpg", frame)
                            print(f"[Hailo] frame={frames} persons={len(boxes)} "
                                  f"best={best_score:.2f} infer_ms={infer_ms:.1f} "
                                  f"loop_fps={frames / (now - start):.1f}", flush=True)
                            last_report = now
                        # Diagnostic rate limit; not a throughput benchmark.
                        time.sleep(max(0, 0.1 - (time.monotonic() - tick)))
                    if frames == 0:
                        raise RuntimeError("No frames processed")
                    save("latest.jpg", frame)
                    print(f"[Done] frames={frames} person_frames={detected_frames} "
                          f"best={best_score:.2f} output={output_dir.resolve()}", flush=True)
                    if detected_frames == 0:
                        print("[Result] Inference ran, but no person exceeded the confidence threshold.", flush=True)
                finally:
                    cap.release()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[Stopped] Camera test interrupted.", flush=True)
        raise SystemExit(130)
