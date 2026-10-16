import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

import numpy as np

from hailo_detector import HailoDetector, person_boxes


class HailoDetectorTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / 'yolov8s_h8.hef'
        self.path.touch()
        self.input = SimpleNamespace(
            name='input', shape=(640, 640, 3), format=SimpleNamespace(type='uint8', order='nhwc'))
        self.output = SimpleNamespace(
            name='nms', format=SimpleNamespace(order='by_class'),
            nms_shape=SimpleNamespace(number_of_classes=80))
        self.hef = Mock()
        self.hef.get_input_vstream_infos.return_value = [self.input]
        self.hef.get_output_vstream_infos.return_value = [self.output]
        self.device = MagicMock()
        self.group = MagicMock()
        self.device.configure.return_value = [self.group]
        self.pipeline = Mock()
        self.pipeline.infer.return_value = {'nms': [[[] for _ in range(80)]]}
        self.hp = SimpleNamespace(
            HEF=Mock(return_value=self.hef), VDevice=MagicMock(),
            HailoSchedulingAlgorithm=SimpleNamespace(NONE='none'),
            HailoStreamInterface=SimpleNamespace(PCIe='pcie'),
            ConfigureParams=Mock(), InputVStreamParams=Mock(), OutputVStreamParams=Mock(),
            InferVStreams=MagicMock(),
            FormatOrder=SimpleNamespace(NHWC='nhwc', HAILO_NMS_BY_CLASS='by_class'),
            FormatType=SimpleNamespace(UINT8='uint8', FLOAT32='float32'))
        self.hp.VDevice.return_value.__enter__.return_value = self.device
        self.hp.InferVStreams.return_value.__enter__.return_value = self.pipeline
        self.cv2 = Mock(COLOR_BGR2RGB=1, FONT_HERSHEY_SIMPLEX=0)
        # Tests use a 640x480 camera frame, so letterboxing doesn't resize it.
        self.cv2.resize.side_effect = lambda frame, size: frame.copy()
        self.cv2.cvtColor.side_effect = lambda frame, code: frame[:, :, ::-1].copy()
        self.modules = patch.dict(sys.modules, {'hailo_platform': self.hp, 'cv2': self.cv2})
        self.modules.start()
        self.addCleanup(self.modules.stop)
        self.frame = np.full((480, 640, 3), [10, 20, 30], dtype=np.uint8)

    def detector(self):
        detector = HailoDetector(self.path)
        self.addCleanup(detector.close)
        return detector

    def test_no_device_allocation_until_first_inference(self):
        detector = self.detector()
        self.hp.VDevice.assert_not_called()
        detector.infer(self.frame, confidence=.5)
        detector.infer(self.frame, confidence=.5)
        self.hp.VDevice.assert_called_once()
        self.hp.InputVStreamParams.make.assert_called_once_with(
            self.group, format_type='uint8', timeout_ms=2000)
        self.hp.OutputVStreamParams.make.assert_called_once_with(
            self.group, format_type='float32', timeout_ms=2000)

    def test_rgb_uint8_letterbox_and_person_coordinates(self):
        classes = [[] for _ in range(80)]
        classes[0] = np.array([[200/640, .25, 440/640, .75, .9]])
        classes[2] = np.array([[0, 0, 1, 1, .99]])
        self.pipeline.infer.return_value = {'nms': [classes]}
        annotated, boxes = self.detector().infer(self.frame, confidence=.5)
        tensor = self.pipeline.infer.call_args.args[0]['input']
        self.assertEqual((1, 640, 640, 3), tensor.shape)
        self.assertEqual(np.uint8, tensor.dtype)
        np.testing.assert_array_equal([30, 20, 10], tensor[0, 80, 0])
        self.assertTrue(np.all(tensor[0, :80] == 114))
        self.assertTrue(np.all(tensor[0, 560:] == 114))
        self.assertEqual([(160, 120, 480, 360, .9)], boxes)
        self.assertIsNot(annotated, self.frame)
        self.cv2.rectangle.assert_called_once()
        self.assertEqual(((160, 120), (480, 360)), self.cv2.rectangle.call_args.args[1:3])

    def test_rejects_wrong_model_contract_before_allocating_device(self):
        cases = ((self.input, 'shape', (320, 320, 3)),
                 (self.input.format, 'order', 'nchw'),
                 (self.input.format, 'type', 'float32'),
                 (self.output.format, 'order', 'by_score'),
                 (self.output.nms_shape, 'number_of_classes', 1))
        for obj, field, value in cases:
            with self.subTest(field=field, value=value), patch.object(obj, field, value):
                with self.assertRaises(ValueError):
                    self.detector()
        self.hp.VDevice.assert_not_called()

    def test_bad_batch_releases_device_and_next_frame_reopens(self):
        detector = self.detector()
        self.pipeline.infer.return_value = {'nms': []}
        with self.assertRaisesRegex(ValueError, 'batch size'):
            detector.infer(self.frame, confidence=.5)
        self.hp.VDevice.return_value.__exit__.assert_called_once()
        self.hp.InferVStreams.return_value.__exit__.assert_called_once()
        self.group.activate.return_value.__exit__.assert_called_once()
        self.pipeline.infer.return_value = {'nms': [[[] for _ in range(80)]]}
        _, boxes = detector.infer(self.frame, confidence=.5)
        self.assertEqual([], boxes)
        self.assertEqual(2, self.hp.VDevice.call_count)

    def test_timeout_propagates_and_closes_device(self):
        detector = self.detector()
        self.pipeline.infer.side_effect = TimeoutError('NPU stalled')
        with self.assertRaisesRegex(TimeoutError, 'NPU stalled'):
            detector.infer(self.frame, confidence=.5)
        self.hp.VDevice.return_value.__exit__.assert_called_once()
        self.cv2.rectangle.assert_not_called()

    def test_activation_failure_closes_previously_created_resources(self):
        detector = self.detector()
        self.group.activate.return_value.__enter__.side_effect = RuntimeError('activation failed')
        with self.assertRaisesRegex(RuntimeError, 'activation failed'):
            detector.infer(self.frame, confidence=.5)
        self.hp.InferVStreams.return_value.__exit__.assert_called_once()
        self.hp.VDevice.return_value.__exit__.assert_called_once()

    def test_close_is_idempotent(self):
        detector = self.detector()
        detector.infer(self.frame, confidence=.5)
        detector.close()
        detector.close()
        self.hp.VDevice.return_value.__exit__.assert_called_once()

    def test_zero_pixel_box_is_discarded_after_rounding(self):
        classes = [[[.5, .5, .50001, .50001, .9]]] + [[] for _ in range(79)]
        self.assertEqual([], person_boxes(classes, 640, 480, .5))

    def test_invalid_input_never_runs_inference(self):
        detector = self.detector()
        with self.assertRaises(ValueError):
            detector.infer(self.frame.astype(np.float32), confidence=.5)
        with self.assertRaises(ValueError):
            detector.infer(self.frame, confidence=.1)
        self.pipeline.infer.assert_not_called()


if __name__ == '__main__':
    unittest.main()
