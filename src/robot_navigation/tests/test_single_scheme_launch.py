"""Validate retained launch entries with Noetic's actual launch parser."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import roslaunch


PACKAGE = Path(__file__).resolve().parents[1]


def load(name, *args):
    return roslaunch.config.load_config_default(
        [(str(PACKAGE / "launch" / name), list(args))], 11311,
        verbose=False)


class SingleSchemeLaunchTest(unittest.TestCase):
    def test_navigation_keeps_actual_planners_and_existing_runtime_values(self):
        config = load("navigation.launch", "planner:=rpp",
                      "localization:=gazebo", "open_rviz:=false")
        nodes = {(n.package, n.type) for n in config.nodes}
        self.assertEqual(nodes, {("map_server", "map_server"),
                                 ("robot_navigation", "gazebo_truth_tf.py"),
                                 ("move_base", "move_base"),
                                 ("robot_navigation", "trajectory_recorder.py")})
        expected = {
            "base_global_planner": "smooth_waypoint_planner/SmoothWaypointPlanner",
            "base_local_planner": "regulated_pure_pursuit_controller/RegulatedPurePursuitController",
            "controller_frequency": 20.0,
            "recovery_behavior_enabled": False,
            "clearing_rotation_allowed": False,
        }
        for key, value in expected.items():
            self.assertEqual(config.params["/move_base/" + key].value, value)

    def test_removed_choices_fail_instead_of_silently_loading_other_planners(self):
        for argument in ("planner:=simple", "planner:=teb", "planner:=dwa",
                         "localization:=amcl", "localization:=jie_ware"):
            with self.subTest(argument=argument), self.assertRaises(Exception):
                load("navigation.launch", argument, "open_rviz:=false")

    def test_mapping_and_saver_resolve_the_retained_nodes(self):
        mapping = load("mapping.launch", "open_rviz:=false")
        self.assertEqual([(n.package, n.type) for n in mapping.nodes],
                         [("gmapping", "slam_gmapping")])
        saver = load("map_saver.launch", "map_output:=/tmp/test-map")
        self.assertEqual([(n.package, n.type, n.args) for n in saver.nodes],
                         [("map_server", "map_saver", "-f /tmp/test-map")])

    def test_competition_uses_controller_plugins_without_animation(self):
        simulation = PACKAGE.parent / "robot_simulation"
        world = ET.parse(simulation / "world/competition.world").getroot()
        signals = [m for m in world.findall("world/model")
                   if m.get("name", "").startswith("traffic_light")]
        self.assertEqual(len(signals), 2)
        for signal in signals:
            plugin = signal.find("plugin[@name='traffic_light_controller']")
            self.assertEqual(plugin.get("filename"), "libtraffic_light_controller.so")
            self.assertEqual([float(plugin.findtext(color + "_duration"))
                              for color in ("red", "green", "yellow")],
                             [10, 15, 3])
        self.assertFalse((simulation / "models/traffic_light_animated").exists())
        self.assertFalse((simulation / "src/traffic_light_animation.cpp").exists())


if __name__ == "__main__":
    unittest.main()
