#!/usr/bin/env python3
"""在独立模型上验证运动学插件；也可直接在已有 Gazebo 中运行。"""

import math
import os
import time
import unittest

import rospy
import tf2_ros
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import DeleteModel, GetModelState, SetModelState, SpawnModel
from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Odometry


def yaw(orientation):
    return math.atan2(2 * (orientation.w * orientation.z +
                          orientation.x * orientation.y),
                      1 - 2 * (orientation.y ** 2 + orientation.z ** 2))


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class GazeboDriveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rospy.init_node("kinematic_drive_test", anonymous=True)
        rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=20)
        cls.name = "kinematic_drive_test_model"
        cls.delete = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
        cls.set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        cls.get_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
        cls.tf_buffer = tf2_ros.Buffer()
        cls.tf_listener = tf2_ros.TransformListener(cls.tf_buffer)
        cls.samples = []
        cls.subscriber = rospy.Subscriber("/kinematic_test/odom", Odometry,
                                         lambda msg: cls.samples.append(msg), queue_size=100)
        cls.publisher = rospy.Publisher("/kinematic_test/cmd_vel", Twist, queue_size=1)
        plugin = os.environ.get("KINEMATIC_DRIVE_PLUGIN", "libgazebo_ros_kinematic_drive.so")
        # 测试模型不占用导航小车的速度、里程计或 TF 名称。
        sdf = '''<sdf version="1.6"><model name="kinematic_drive_test_model">
          <static>true</static>
          <link name="base"><inertial><mass>1</mass>
          <inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>
          <collision name="body"><geometry><box><size>0.2 0.2 0.2</size>
          </box></geometry></collision></link>
          <link name="left_wheel"><pose>0 0.064 0 0 0 0</pose></link>
          <link name="right_wheel"><pose>0 -0.064 0 0 0 0</pose></link>
          <joint name="wheel_left_joint" type="revolute">
            <parent>base</parent><child>left_wheel</child>
            <axis><xyz>0 1 0</xyz></axis></joint>
          <joint name="wheel_right_joint" type="revolute">
            <parent>base</parent><child>right_wheel</child>
            <axis><xyz>0 1 0</xyz></axis></joint>
          <plugin name="drive" filename="%s">
            <robotNamespace>/kinematic_test</robotNamespace>
            <odometryFrame>kinematic_test_odom</odometryFrame>
            <robotBaseFrame>kinematic_test_base</robotBaseFrame>
          </plugin></model></sdf>''' % plugin
        spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = 10, 10, 1
        pose.orientation.w = 1
        result = spawn(cls.name, sdf, "", pose, "world")
        if not result.success:
            raise RuntimeError(result.status_message)
        deadline = time.monotonic() + 10
        while not cls.publisher.get_num_connections() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not cls.publisher.get_num_connections():
            cls.delete(cls.name)
            raise RuntimeError("Kinematic plugin did not subscribe to cmd_vel")

    @classmethod
    def tearDownClass(cls):
        cls.publisher.publish(Twist())
        cls.delete(cls.name)
        cls.subscriber.unregister()
        cls.publisher.unregister()

    def setUp(self):
        self.publisher.publish(Twist())
        rospy.sleep(0.1)
        state = ModelState(model_name=self.name, reference_frame="world")
        state.pose.position.x, state.pose.position.y, state.pose.position.z = 10, 10, 1
        state.pose.orientation.w = 1
        self.assertTrue(self.set_state(state).success)
        rospy.sleep(0.1)
        self.samples.clear()

    def drive(self, linear, angular, duration=1.5):
        command = Twist()
        command.linear.x, command.angular.z = linear, angular
        start = rospy.Time.now().to_sec()
        deadline = time.monotonic() + 20
        while rospy.Time.now().to_sec() - start < duration:
            if time.monotonic() > deadline:
                self.fail("Gazebo simulation time stopped")
            self.publisher.publish(command)
            time.sleep(0.01)
        samples = list(self.samples)
        self.publisher.publish(Twist())
        # 排除命令开始、停止边缘，按 odom 的仿真时间而非墙钟时间检查。
        samples = [msg for msg in samples if msg.header.stamp.to_sec() > start + 0.15]
        self.assertGreater(len(samples), 10)
        return samples

    def test_constant_rotation_and_truth_tf(self):
        samples = self.drive(0, 1)
        first = samples[0]
        for msg in samples[1:]:
            dt = (msg.header.stamp - first.header.stamp).to_sec()
            self.assertAlmostEqual(angle_difference(yaw(msg.pose.pose.orientation),
                                                    yaw(first.pose.pose.orientation)), dt, places=6)
            self.assertAlmostEqual(msg.pose.pose.position.x, 10, places=7)
            self.assertAlmostEqual(msg.pose.pose.position.y, 10, places=7)
        last = samples[-1]
        transform = self.tf_buffer.lookup_transform("kinematic_test_odom", "kinematic_test_base",
                                                     last.header.stamp, rospy.Duration(2))
        self.assertAlmostEqual(transform.transform.rotation.z,
                               last.pose.pose.orientation.z, places=10)
        state = self.get_state(self.name, "world")
        self.assertTrue(state.success)
        self.assertAlmostEqual(state.pose.position.x, 10, places=7)
        self.assertAlmostEqual(last.twist.twist.angular.z, 1, places=7)

    def test_arc_matches_world_pose(self):
        samples = self.drive(0.7, 1.2)
        first = samples[0]
        heading = yaw(first.pose.pose.orientation)
        for msg in samples[1:]:
            dt = (msg.header.stamp - first.header.stamp).to_sec()
            expected_x = first.pose.pose.position.x + 0.7 / 1.2 * (
                math.sin(heading + 1.2 * dt) - math.sin(heading))
            expected_y = first.pose.pose.position.y + 0.7 / 1.2 * (
                math.cos(heading) - math.cos(heading + 1.2 * dt))
            self.assertAlmostEqual(msg.pose.pose.position.x, expected_x, places=6)
            self.assertAlmostEqual(msg.pose.pose.position.y, expected_y, places=6)
        state = self.get_state(self.name, "world")
        self.assertLess(math.hypot(state.pose.position.x - samples[-1].pose.pose.position.x,
                                   state.pose.position.y - samples[-1].pose.pose.position.y), 0.05)

    def test_timeout_and_invalid_command_stop(self):
        command = Twist()
        command.linear.x = 0.7
        self.publisher.publish(command)
        rospy.sleep(0.8)
        before = self.get_state(self.name, "world")
        rospy.sleep(0.2)
        after = self.get_state(self.name, "world")
        self.assertAlmostEqual(before.pose.position.x, after.pose.position.x, places=7)
        self.assertAlmostEqual(after.twist.linear.x, 0, places=7)
        self.drive(0.7, 0, duration=0.5)
        command.linear.x = float("nan")
        self.publisher.publish(command)
        rospy.sleep(0.1)
        before = self.get_state(self.name, "world")
        rospy.sleep(0.2)
        after = self.get_state(self.name, "world")
        self.assertAlmostEqual(before.pose.position.x, after.pose.position.x, places=7)


if __name__ == "__main__":
    import rostest
    rostest.rosrun("robot_kinematic_simulator", "gazebo_drive", GazeboDriveTest)
