import importlib.util
import unittest
from pathlib import Path
from unittest.mock import Mock, patch


spec = importlib.util.spec_from_file_location(
    "mission", Path(__file__).resolve().parents[1] / "scripts/mission.py")
mission = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mission)


class MissionFinishTest(unittest.TestCase):
    def setUp(self):
        self.node = mission.MissionController.__new__(mission.MissionController)
        self.node.action_progress = (1, True)
        self.node.stop_route_service = Mock(return_value=Mock(success=True))
        self.node.velocity_publisher = Mock()
        self.node.finish_completed = False
        self.node.rotate_to_yaw = Mock()
        self.node.wait_for_target_yaw = Mock(return_value=True)

    def status(self, state):
        message = mission.GoalStatusArray()
        entry = mission.GoalStatus()
        entry.status = state
        message.status_list = [entry]
        self.node.move_base_status_callback(message)

    def test_cancellation_is_confirmed_before_rotation(self):
        states = iter([mission.GoalStatus.PREEMPTING, mission.GoalStatus.PREEMPTED])

        def update():
            self.node.rotate_to_yaw.assert_not_called()
            self.status(next(states))

        with patch.object(mission.rospy, "Rate") as rate, \
                patch.object(mission.rospy, "is_shutdown", return_value=False), \
                patch.object(mission.rospy, "loginfo"):
            rate.return_value.sleep.side_effect = update
            self.assertTrue(self.node.finish_at_last_waypoint())
        self.node.rotate_to_yaw.assert_called_once_with(0)
        self.assertTrue(self.node.finish_completed)
        for command in self.node.velocity_publisher.publish.call_args_list:
            self.assertEqual(command.args[0].linear.x, 0)
            self.assertEqual(command.args[0].angular.z, 0)

    def test_stale_idle_status_cannot_allow_rotation(self):
        self.node.action_progress = (1, False)
        with patch.object(mission.rospy, "Rate"), \
                patch.object(mission.rospy, "is_shutdown", return_value=False), \
                patch.object(mission.rospy, "logerr"):
            self.assertFalse(self.node.finish_at_last_waypoint())
        self.node.rotate_to_yaw.assert_not_called()
        self.assertFalse(self.node.finish_completed)

    def test_stop_failure_cannot_allow_rotation(self):
        self.node.stop_route_service.return_value.success = False
        with patch.object(mission.rospy, "logerr"):
            self.assertFalse(self.node.finish_at_last_waypoint())
        self.node.rotate_to_yaw.assert_not_called()

    def test_finished_action_still_stops_before_rotation(self):
        self.node.route_state = "FINISHED"
        with patch.object(self.node, "stop_navigation_for_finish", return_value=True) as stop, \
                patch.object(mission.rospy, "loginfo"):
            self.assertTrue(self.node.finish_at_last_waypoint())
        stop.assert_called_once()
        self.node.rotate_to_yaw.assert_called_once_with(0)

    def run_completion_branch(self, status, near_last, finish_success=True):
        self.node.route_state = status
        self.node.route_positions = [(0.0, 0.0)]
        self.node.robot_map_position = (0.0, 0.0) if near_last else (1.0, 0.0)
        self.node.task_position_tolerance = 0.1
        for kind in ("traffic_light", "person", "plate"):
            setattr(self.node, kind + "_waypoints", [])
            setattr(self.node, "completed_" + kind + "_waypoints", set())
        self.node.recognized_person_total = 16
        self.node.people_per_street = {"A": 10, "B": 6}
        self.node.visitors_per_street = {"A": 1, "B": 1}
        self.node.finish_at_last_waypoint = Mock(return_value=finish_success)

        def start(_request):
            self.node.route_cursor = 0
            self.node.return_to_finish_allowed = True
            return Mock(success=True)

        self.node.start_route_service = Mock(side_effect=start)
        with patch.object(mission.rospy, "Rate"), \
                patch.object(mission.rospy, "is_shutdown", return_value=False), \
                patch.object(mission.rospy, "loginfo") as log:
            self.node.run()
        return [call.args for call in log.call_args_list
                if call.args[0].startswith("共检测到")]

    def test_near_final_waypoint_prints_recorded_person_summary(self):
        summaries = self.run_completion_branch("FOLLOWING", near_last=True)
        self.assertEqual(len(summaries), 1)
        self.assertEqual(summaries[0][1:], (16, 10, 6, 1, 1))

    def test_finished_status_prints_same_recorded_person_summary(self):
        summaries = self.run_completion_branch("FINISHED", near_last=False)
        self.assertEqual(len(summaries), 1)
        self.assertEqual(summaries[0][1:], (16, 10, 6, 1, 1))

    def test_failed_finish_does_not_print_success_summary(self):
        for status, near_last in (("FOLLOWING", True), ("FINISHED", False)):
            with self.subTest(status=status):
                summaries = self.run_completion_branch(
                    status, near_last, finish_success=False)
                self.assertEqual(summaries, [])


if __name__ == "__main__":
    unittest.main()
