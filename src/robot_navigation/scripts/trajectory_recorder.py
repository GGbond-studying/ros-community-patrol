#!/usr/bin/env python3
"""采集参考路线、Gazebo 实际轨迹和速度指令，退出时导出 CSV 与对比图。"""

import csv
import os

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path


class TrajectoryRecorder:
    """保存 RPP 运行期间的参考与实测数据，供后续检查跟踪误差。"""

    def __init__(self):
        self.reference_path_topic = rospy.get_param(
            "~global_plan_topic", "/move_base/SmoothWaypointPlanner/reference_path")
        self.uses_fixed_reference = self.reference_path_topic.rstrip("/").endswith("/reference_path")
        self.model_states_topic = rospy.get_param(
            "~gazebo_states_topic", "/gazebo/model_states")
        self.tracked_model_name = rospy.get_param(
            "~gazebo_model_name", "robot_description")
        self.sampling_interval = rospy.get_param("~sample_period", 0.1)
        self.session_label = rospy.get_param("~run_name", "")
        # 未指定输出位置时，使用导航功能包下的 output 目录。
        navigation_package_directory = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        default_output_directory = os.path.join(navigation_package_directory, "output")
        self.output_directory = os.path.expanduser(
            rospy.get_param("~output_dir", default_output_directory))
        if self.session_label:
            # run_name 非空时作为输出子目录，使用相同名称仍会覆盖已有文件。
            self.output_directory = os.path.join(self.output_directory, self.session_label)
        os.makedirs(self.output_directory, exist_ok=True)

        self.reference_points = []
        self.reference_length = 0.0
        self.measured_positions = []
        self.velocity_samples = []
        self.cached_world_position = None

        rospy.Subscriber(self.reference_path_topic, Path, self._plan_callback, queue_size=1)
        rospy.Subscriber(self.model_states_topic, ModelStates,
                         self._gazebo_states_callback, queue_size=1)
        rospy.Subscriber("/cmd_vel", Twist, self._cmd_callback, queue_size=10)
        rospy.Timer(rospy.Duration(self.sampling_interval), self._sample_pose)
        rospy.on_shutdown(self.save)
        rospy.loginfo("轨迹记录已启动：plan=%s，Gazebo真值=%s[%s]，输出目录=%s",
                      self.reference_path_topic, self.model_states_topic,
                      self.tracked_model_name, self.output_directory)

    def _plan_callback(self, message):
        # reference_path 保留完整曲线；使用裁剪话题时选择收到的最长参考。
        incoming_reference = [(message_pose.pose.position.x, message_pose.pose.position.y) for message_pose in message.poses]
        if len(incoming_reference) < 2:
            return
        incoming_reference_length = sum(
            ((incoming_reference[segment_index][0] - incoming_reference[segment_index - 1][0]) ** 2 +
             (incoming_reference[segment_index][1] - incoming_reference[segment_index - 1][1]) ** 2) ** 0.5
            for segment_index in range(1, len(incoming_reference)))
        if self.uses_fixed_reference and incoming_reference == self.reference_points:
            return
        if (self.uses_fixed_reference or not self.reference_points or
                incoming_reference_length > self.reference_length + 1e-6):
            self.reference_points = incoming_reference
            self.reference_length = incoming_reference_length
            # 收到参考曲线就更新 CSV，运行中也可以检查规划结果。
            self._write_csv(os.path.join(self.output_directory, "global_plan.csv"),
                            ("x", "y"), self.reference_points)

    def _cmd_callback(self, message):
        self.velocity_samples.append(
            (rospy.Time.now().to_sec(), message.linear.x, message.angular.z))

    def _gazebo_states_callback(self, message):
        """按模型名称在 ModelStates 中查找机器人的 world 位姿。"""
        try:
            robot_model_index = message.name.index(self.tracked_model_name)
        except ValueError:
            rospy.logwarn_throttle(
                5.0, "Gazebo 中未找到模型 '%s'，请设置 ~gazebo_model_name；当前模型：%s",
                self.tracked_model_name, list(message.name))
            return
        message_pose = message.pose[robot_model_index]
        self.cached_world_position = (message_pose.position.x, message_pose.position.y)

    def _sample_pose(self, _event):
        # 采样直接读取 world 真值，用于独立于导航 TF 的轨迹对照。
        if self.cached_world_position is None:
            return
        sample_time = rospy.Time.now().to_sec()
        self.measured_positions.append(
            (sample_time, self.cached_world_position[0], self.cached_world_position[1]))

    @staticmethod
    def _write_csv(output_file_path, column_names, records):
        with open(output_file_path, "w", newline="") as csv_file:
            csv_writer = csv.writer(csv_file)
            csv_writer.writerow(column_names)
            csv_writer.writerows(records)

    def save(self):
        if not self.reference_points and not self.measured_positions and not self.velocity_samples:
            rospy.logwarn("没有采集到路线或实际位姿，不生成轨迹文件")
            return

        self._write_csv(os.path.join(self.output_directory, "global_plan.csv"),
                        ("x", "y"), self.reference_points)
        self._write_csv(os.path.join(self.output_directory, "actual_trajectory.csv"),
                        ("time", "x", "y"), self.measured_positions)
        self._write_csv(os.path.join(self.output_directory, "cmd_vel.csv"),
                        ("time", "linear_x", "angular_z"), self.velocity_samples)
        self._plot()
        rospy.loginfo("轨迹已保存到 %s", self.output_directory)

    def _plot(self):
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as pyplot
        except ImportError:
            rospy.logwarn("未安装 matplotlib，已保留 CSV 文件，跳过 PNG 绘图")
            return

        trajectory_figure, trajectory_axes = pyplot.subplots(figsize=(8, 6))
        if self.reference_points:
            trajectory_axes.plot([sample[0] for sample in self.reference_points], [sample[1] for sample in self.reference_points],
                      "b--", linewidth=1.5, label="global plan")
        if self.measured_positions:
            trajectory_axes.plot([sample[1] for sample in self.measured_positions], [sample[2] for sample in self.measured_positions],
                      "r-", linewidth=1.5, label="actual trajectory")
            trajectory_axes.scatter(self.measured_positions[0][1], self.measured_positions[0][2], c="green", label="start", zorder=3)
            trajectory_axes.scatter(self.measured_positions[-1][1], self.measured_positions[-1][2], c="black", label="end", zorder=3)
        trajectory_axes.set_title("Global plan vs. actual trajectory")
        trajectory_axes.set_xlabel("x [m]")
        trajectory_axes.set_ylabel("y [m]")
        trajectory_axes.axis("equal")
        trajectory_axes.grid(True)
        trajectory_axes.legend()
        trajectory_figure.tight_layout()
        trajectory_figure.savefig(os.path.join(self.output_directory, "trajectory_comparison.png"), dpi=150)
        pyplot.close(trajectory_figure)


if __name__ == "__main__":
    rospy.init_node("trajectory_recorder")
    TrajectoryRecorder()
    rospy.spin()
