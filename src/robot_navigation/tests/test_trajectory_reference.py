import csv
import importlib.util
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Path as PathMessage

spec = importlib.util.spec_from_file_location(
    "trajectory_recorder", Path(__file__).resolve().parents[1] / "scripts/trajectory_recorder.py")
recorder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(recorder)


class TrajectoryReferenceTest(unittest.TestCase):
    def test_reference_saved_immediately_and_shorter_new_task_replaces_old(self):
        node = recorder.TrajectoryRecorder.__new__(recorder.TrajectoryRecorder)
        node.reference_points = []
        node.reference_length = 0.0
        node.uses_fixed_reference = True
        with tempfile.TemporaryDirectory() as directory:
            node.output_directory = directory
            for length in (4.0, 1.0):
                path = PathMessage()
                path.poses = [PoseStamped(), PoseStamped()]
                path.poses[1].pose.position.x = length
                node._plan_callback(path)
                with open(Path(directory) / "global_plan.csv", newline="") as source:
                    rows = list(csv.reader(source))
                self.assertEqual(rows[0], ["x", "y"])
                self.assertEqual(float(rows[-1][0]), length)
                self.assertEqual(node.reference_length, length)

    def test_world_pose_and_velocity_exports_keep_the_existing_csv_contract(self):
        node = recorder.TrajectoryRecorder.__new__(recorder.TrajectoryRecorder)
        node.tracked_model_name = "robot_description"
        node.reference_points = [(0.0, 0.0), (1.0, 1.0)]
        node.measured_positions = []
        node.velocity_samples = []
        node.cached_world_position = None
        node._plot = Mock()
        states = ModelStates()
        states.name = ["other_model", "robot_description"]
        other_pose, robot_pose = Pose(), Pose()
        other_pose.position.x = 99.0
        robot_pose.position.x, robot_pose.position.y = 1.25, -0.5
        states.pose = [other_pose, robot_pose]
        command = Twist()
        command.linear.x, command.angular.z = 0.2, -0.4

        with tempfile.TemporaryDirectory() as directory:
            node.output_directory = directory
            with patch.object(recorder.rospy.Time, "now",
                              return_value=recorder.rospy.Time.from_sec(12.5)), \
                    patch.object(recorder.rospy, "loginfo"):
                node._sample_pose(None)  # 无真值时不写伪造位姿。
                self.assertEqual(node.measured_positions, [])
                node._gazebo_states_callback(states)
                node._sample_pose(None)
                node._cmd_callback(command)
                node.save()
            expected = {
                "global_plan.csv": [["x", "y"], ["0.0", "0.0"], ["1.0", "1.0"]],
                "actual_trajectory.csv": [["time", "x", "y"], ["12.5", "1.25", "-0.5"]],
                "cmd_vel.csv": [["time", "linear_x", "angular_z"], ["12.5", "0.2", "-0.4"]],
            }
            for filename, expected_rows in expected.items():
                with open(Path(directory) / filename, newline="") as source:
                    self.assertEqual(list(csv.reader(source)), expected_rows)
            node._plot.assert_called_once()


if __name__ == "__main__":
    unittest.main()
