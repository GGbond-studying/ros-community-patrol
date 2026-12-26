#!/usr/bin/env python3
"""为 Gazebo 真值里程计补齐固定的 map → odom 坐标关系。"""

import math
import xml.etree.ElementTree as ET

import rospy
import tf
import tf2_ros
from geometry_msgs.msg import TransformStamped


class GazeboTruthTF:
    def __init__(self):
        self.map_frame_id = rospy.get_param("~map_frame", "map")
        self.odom_frame_id = rospy.get_param("~odom_frame", "odom")
        self.robot_frame_id = rospy.get_param("~base_frame", "base_footprint")
        self.map_offset_x = float(rospy.get_param("~world_to_map_x", 0.0))
        self.map_offset_y = float(rospy.get_param("~world_to_map_y", 0.0))
        self.map_offset_yaw = float(rospy.get_param("~world_to_map_yaw", 0.0))
        self.validate_plugin(rospy.get_param("/robot_description"),
                             self.odom_frame_id, self.robot_frame_id)
        self.static_tf_publisher = tf2_ros.StaticTransformBroadcaster()
        self.static_tf_publisher.sendTransform(self.make_transform())
        rospy.loginfo("Gazebo world odometry: static %s -> %s, base=%s",
                      self.map_frame_id, self.odom_frame_id, self.robot_frame_id)

    @staticmethod
    def validate_plugin(robot_description_xml, odom_frame, base_frame):
        """检查里程计来源，只有 world 真值模式才能使用该固定变换。"""
        urdf_root = ET.fromstring(robot_description_xml)
        odometry_plugins = [
            drive_plugin for drive_plugin in urdf_root.iter("plugin")
            if drive_plugin.get("filename") in (
                "libgazebo_ros_diff_drive.so", "libgazebo_ros_kinematic_drive.so")]
        if len(odometry_plugins) != 1:
            raise ValueError("Expected exactly one Gazebo world odometry drive plugin")
        drive_plugin = odometry_plugins[0]
        if drive_plugin.findtext("odometrySource", "").strip() != "world":
            raise ValueError("Gazebo drive odometrySource must be world")
        if drive_plugin.findtext("odometryFrame", "odom").strip() != odom_frame:
            raise ValueError("Gazebo drive odometryFrame does not match odom_frame")
        if drive_plugin.findtext("robotBaseFrame", "base_footprint").strip() != base_frame:
            raise ValueError("Gazebo drive robotBaseFrame does not match base_frame")
        for tf_option in ("publishOdomTF", "publishTf"):
            if drive_plugin.findtext(tf_option, "true").strip().lower() not in ("true", "1"):
                raise ValueError("Gazebo drive %s must be enabled" % tf_option)

    def make_transform(self):
        """world 真值已包含模型位姿，因此 map → odom 直接采用 world → map 偏移。"""
        transform_offsets = (self.map_offset_x, self.map_offset_y, self.map_offset_yaw)
        if not all(math.isfinite(value) for value in transform_offsets):
            raise ValueError("World-to-map offsets must be finite")
        if (not self.map_frame_id or not self.odom_frame_id or
                self.map_frame_id == self.odom_frame_id):
            raise ValueError("Map and odom frames must be nonempty and distinct")
        map_to_odom_transform = TransformStamped()
        map_to_odom_transform.header.stamp = rospy.Time.now()
        map_to_odom_transform.header.frame_id = self.map_frame_id
        map_to_odom_transform.child_frame_id = self.odom_frame_id
        map_to_odom_transform.transform.translation.x = self.map_offset_x
        map_to_odom_transform.transform.translation.y = self.map_offset_y
        # 出生的平移和高度已包含在 world 真值中，此处不再重复补偿。
        map_odom_quaternion = tf.transformations.quaternion_from_euler(
            0, 0, self.map_offset_yaw)
        (map_to_odom_transform.transform.rotation.x,
         map_to_odom_transform.transform.rotation.y,
         map_to_odom_transform.transform.rotation.z,
         map_to_odom_transform.transform.rotation.w) = map_odom_quaternion
        return map_to_odom_transform


if __name__ == "__main__":
    rospy.init_node("gazebo_truth_tf")
    try:
        truth_tf_node = GazeboTruthTF()
    except (KeyError, ValueError, ET.ParseError) as exc:
        rospy.logfatal("Gazebo truth TF configuration error: %s", exc)
        raise SystemExit(1)
    rospy.spin()
