import importlib.util
import math
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

spec = importlib.util.spec_from_file_location(
    "gazebo_truth_tf", Path(__file__).resolve().parents[1] / "scripts/gazebo_truth_tf.py")
truth = importlib.util.module_from_spec(spec)
spec.loader.exec_module(truth)

DESCRIPTION = """<robot><gazebo>
<plugin filename="libgazebo_ros_diff_drive.so">
<odometrySource>world</odometrySource>
<odometryFrame>odom</odometryFrame>
<robotBaseFrame>base_footprint</robotBaseFrame>
<publishOdomTF>true</publishOdomTF><publishTf>true</publishTf>
</plugin></gazebo></robot>"""


class GazeboTruthTFTest(unittest.TestCase):
    def setUp(self):
        self.node = truth.GazeboTruthTF.__new__(truth.GazeboTruthTF)
        self.node.map_frame_id = "map"
        self.node.odom_frame_id = "odom"
        self.node.map_offset_x = self.node.map_offset_y = 0.0
        self.node.map_offset_yaw = 0.0

    def make_transform(self):
        with patch.object(truth.rospy.Time, "now", return_value=truth.rospy.Time(0)):
            return self.node.make_transform()

    def test_world_aligned_map_is_identity_even_at_zero_sim_time(self):
        transform = self.make_transform()
        self.assertEqual(transform.header.frame_id, "map")
        self.assertEqual(transform.child_frame_id, "odom")
        self.assertEqual(transform.transform.translation.x, 0)
        self.assertEqual(transform.transform.translation.y, 0)
        self.assertEqual(transform.transform.translation.z, 0)
        self.assertEqual(transform.transform.rotation.w, 1)

    def test_offset_reconstructs_map_pose_without_subtracting_spawn(self):
        self.node.map_offset_x = 5
        self.node.map_offset_y = -2
        self.node.map_offset_yaw = math.pi / 2
        transform = self.make_transform().transform
        q = transform.rotation
        yaw = truth.tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
        # 出生位置 world=(0.4, 0.4)，map 中应为 (4.6, -1.6)。
        self.assertAlmostEqual(transform.translation.x + math.cos(yaw) * 0.4 -
                               math.sin(yaw) * 0.4, 4.6)
        self.assertAlmostEqual(transform.translation.y + math.sin(yaw) * 0.4 +
                               math.cos(yaw) * 0.4, -1.6)

    def test_invalid_offsets_and_frames_are_rejected(self):
        for value in (float("nan"), float("inf")):
            self.node.map_offset_x = value
            with self.assertRaises(ValueError):
                self.make_transform()
        self.node.map_offset_x = 0
        for frame in ("", "map"):
            self.node.odom_frame_id = frame
            with self.assertRaises(ValueError):
                self.make_transform()

    def test_world_plugin_is_accepted(self):
        truth.GazeboTruthTF.validate_plugin(DESCRIPTION, "odom", "base_footprint")

    def test_kinematic_world_plugin_is_accepted_and_dual_drives_are_rejected(self):
        kinematic = DESCRIPTION.replace("libgazebo_ros_diff_drive.so",
                                        "libgazebo_ros_kinematic_drive.so")
        truth.GazeboTruthTF.validate_plugin(kinematic, "odom", "base_footprint")
        both = DESCRIPTION.replace("</robot>",
                                   kinematic.split("<robot>")[1])
        with self.assertRaises(ValueError):
            truth.GazeboTruthTF.validate_plugin(both, "odom", "base_footprint")

    def test_encoder_missing_duplicate_and_mismatched_plugins_are_rejected(self):
        descriptions = [
            DESCRIPTION.replace(">world<", ">encoder<"),
            "<robot/>",
            DESCRIPTION.replace("</gazebo>",
                                DESCRIPTION.split("<gazebo>")[1].split("</gazebo>")[0] +
                                "</gazebo>"),
            DESCRIPTION.replace(">odom<", ">other_odom<"),
            DESCRIPTION.replace(">base_footprint<", ">base_link<"),
            DESCRIPTION.replace("<publishOdomTF>true", "<publishOdomTF>false"),
            DESCRIPTION.replace("<publishTf>true", "<publishTf>false"),
        ]
        for description in descriptions:
            with self.subTest(description=description), self.assertRaises(ValueError):
                truth.GazeboTruthTF.validate_plugin(description, "odom", "base_footprint")

    def test_constructor_publishes_static_once_without_tf_lookup_or_model_states(self):
        params = {"/robot_description": DESCRIPTION}
        def get_param(name, *default):
            return params.get(name, default[0] if default else None)
        broadcaster = Mock()
        with patch.object(truth.rospy, "get_param", side_effect=get_param), \
                patch.object(truth.rospy, "loginfo"), \
                patch.object(truth.rospy.Time, "now", return_value=truth.rospy.Time(0)), \
                patch.object(truth.tf2_ros, "StaticTransformBroadcaster",
                             return_value=broadcaster), \
                patch.object(truth.rospy, "Subscriber") as subscriber, \
                patch.object(truth.tf, "TransformListener") as listener:
            truth.GazeboTruthTF()
        broadcaster.sendTransform.assert_called_once()
        subscriber.assert_not_called()
        listener.assert_not_called()


if __name__ == "__main__":
    unittest.main()
