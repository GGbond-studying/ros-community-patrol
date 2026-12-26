import importlib.util
import unittest
from pathlib import Path
from unittest.mock import Mock, call, patch


spec = importlib.util.spec_from_file_location(
    "mission", Path(__file__).resolve().parents[1] / "scripts/mission.py")
mission = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mission)


class MissionDispatchTest(unittest.TestCase):
    def setUp(self):
        self.node = mission.MissionController.__new__(mission.MissionController)

    def test_future_completed_and_out_of_range_tasks_are_skipped(self):
        self.node.route_cursor = 3
        self.node.is_near_waypoint = Mock(side_effect=lambda index: index != 2)
        completed = {0}
        handler = Mock(return_value=True)
        self.assertTrue(self.node._run_pending_tasks([0, 1, 2, 4], completed, handler))
        handler.assert_called_once_with(1)
        self.assertEqual(completed, {0, 1})
        self.assertEqual(self.node.is_near_waypoint.call_args_list, [call(1), call(2)])

    def test_failed_task_is_not_completed_and_later_tasks_are_not_called(self):
        self.node.route_cursor = 3
        self.node.is_near_waypoint = Mock(return_value=True)
        completed = set()
        handler = Mock(side_effect=[True, False])
        self.assertFalse(self.node._run_pending_tasks([0, 1, 2], completed, handler))
        self.assertEqual(handler.call_args_list, [call(0), call(1)])
        self.assertEqual(completed, {0})

    def test_index_update_during_task_is_used_for_next_task(self):
        self.node.route_cursor = 0
        self.node.is_near_waypoint = Mock(return_value=True)
        completed = set()

        def handle(index):
            self.node.route_cursor = index + 1
            return True

        handler = Mock(side_effect=handle)
        self.assertTrue(self.node._run_pending_tasks([0, 1], completed, handler))
        self.assertEqual(handler.call_args_list, [call(0), call(1)])
        self.assertEqual(completed, {0, 1})

    def test_task_order_and_traffic_light_numbering_are_preserved(self):
        def start(_request):
            self.node.route_cursor = 0
            return Mock(success=True)

        self.node.start_route_service = Mock(side_effect=start)
        self.node.route_state = "FOLLOWING"
        self.node.route_positions = [(1.0, 1.0), (2.0, 2.0)]
        self.node.robot_map_position = None
        self.node.task_position_tolerance = 0.1
        self.node.is_near_waypoint = Mock(return_value=True)
        calls = Mock()
        for kind, method in (("traffic_light", "check_traffic_light"),
                             ("person", "run_person_task"),
                             ("plate", "run_plate_task")):
            setattr(self.node, kind + "_waypoints", [0])
            setattr(self.node, "completed_" + kind + "_waypoints", set())
            callback = Mock(return_value=True)
            setattr(self.node, method, callback)
            calls.attach_mock(callback, kind)
        with patch.object(mission.rospy, "is_shutdown", side_effect=[False, True]), \
                patch.object(mission.rospy, "Rate"), \
                patch.object(mission.rospy, "loginfo"):
            self.node.run()
        self.assertEqual(calls.mock_calls, [call.traffic_light(1), call.person(0), call.plate(0)])


if __name__ == "__main__":
    unittest.main()
