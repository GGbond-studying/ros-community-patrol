"""Exercise the ROS detector's parameter wiring with Ultralytics' real NMS."""
import importlib.util
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import torch
from ultralytics.engine.results import Results
from ultralytics.utils.nms import non_max_suppression


spec = importlib.util.spec_from_file_location(
    "detect_ros", Path(__file__).resolve().parents[1] / "src/detect_ros.py")
detector = importlib.util.module_from_spec(spec)
spec.loader.exec_module(detector)


class AgnosticNmsTest(unittest.TestCase):
    def detect_counts(self, agnostic):
        model = Mock()
        model.names = {0: "community", 1: "non-community"}

        def predict(image, **kwargs):
            # Two classes describe the same person; another person is separate.
            prediction = torch.tensor([
                [100., 100., 180.], [100., 100., 100.],
                [40., 40., 40.], [80., 80., 80.],
                [.60, .0, .90], [.0, .83, .0],
            ]).unsqueeze(0)
            boxes = non_max_suppression(
                prediction, conf_thres=kwargs["conf"],
                iou_thres=kwargs["iou"],
                agnostic=kwargs.get("agnostic_nms", False),
                max_det=kwargs["max_det"])[0]
            return [Results(image, "test.jpg", model.names, boxes=boxes)]

        model.side_effect = predict
        with tempfile.TemporaryDirectory() as save_dir:
            params = {"~weights": "unused.pt", "~agnostic_nms": agnostic,
                      "~view_image": False, "~publish_image": False,
                      "~save_dir": save_dir}
            with patch.object(detector.rospy, "get_param",
                              side_effect=lambda key, default=None: params.get(key, default)), \
                    patch.object(detector, "YOLO", return_value=model), \
                    patch.object(detector, "get_topic_type", return_value=("sensor_msgs/Image", None, None)), \
                    patch.object(detector.rospy, "Subscriber"), \
                    patch.object(detector.rospy, "Publisher"), \
                    patch.object(detector.rospy, "Service"), \
                    patch.object(detector.rospy, "loginfo"):
                node = detector.YoloDetector()
                node.cached_camera_frame = np.zeros((240, 240, 3), dtype=np.uint8)
                response = node.detect_callback(detector.detectRequest(detect_flag=1))
        return response.result

    def test_class_agnostic_nms_counts_overlapping_person_once(self):
        self.assertEqual(self.detect_counts(True), "community:1, non-community:1")

    def test_disabled_parameter_preserves_class_specific_nms(self):
        self.assertEqual(self.detect_counts(False), "community:2, non-community:1")


if __name__ == "__main__":
    unittest.main()
