#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math

import rospy
import tf
from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger, TriggerRequest

from robot_navigation.srv import detect, detectRequest


class MissionController(object):
    def __init__(self):
        rospy.init_node("mission", anonymous=False)
        rospy.on_shutdown(self.shutdown)

        self.velocity_publisher = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        self.route_cursor = -1
        self.route_state = "IDLE"
        self.finish_completed = False
        self.return_to_finish_allowed = False
        self.action_progress = (0, True)
        self.robot_heading = None
        self.robot_map_position = None
        self.route_frame = "map"
        self.pose_transformer = tf.TransformListener()
        self.route_positions = []
        self.route_pose_messages = []
        # 配置文件采用从 1 开始的航点 ID，运行时转换成列表索引。
        # 任务点列表从 ROS 参数读取，调整路线无需改动识别调用流程。
        self.traffic_light_waypoints = self._get_waypoint_ids(
            "~traffic_light_waypoints", [1])
        self.person_waypoints = self._get_waypoint_ids(
            "~person_waypoints", [2, 4, 6, 8])
        self.plate_waypoints = self._get_waypoint_ids(
            "~plate_waypoints", [10, 11, 12])
        self.completed_traffic_light_waypoints = set()
        self.completed_person_waypoints = set()
        self.completed_plate_waypoints = set()
        self.recognized_person_total = 0
        self.people_per_street = {"A": 0, "B": 0}
        self.visitors_per_street = {"A": 0, "B": 0}

        # 转向闭环使用航点所在坐标系的平面绝对 yaw。
        # 较大航向误差使用配置转速，进入目标附近后按误差减速。
        self.turn_speed_limit = rospy.get_param("~turn_angular_speed", 1.0)
        self.turn_minimum_speed = rospy.get_param("~turn_min_angular_speed", 0.18)
        self.turn_final_minimum_speed = rospy.get_param("~turn_final_angular_speed", 0.06)
        self.heading_proportional_gain = rospy.get_param("~turn_kp", 1.8)
        self.turn_slowdown_angle_deg = rospy.get_param("~turn_slowdown_deg", 20.0)
        self.heading_tolerance_deg = rospy.get_param("~turn_tolerance_deg", 2.0)
        self.turn_settle_seconds = rospy.get_param("~turn_settle_time", 0.5)
        self.heading_check_timeout = rospy.get_param("~turn_verify_timeout", 2.0)
        self.task_position_tolerance = rospy.get_param("~task_waypoint_tolerance", 0.1)

        self.start_route_service = rospy.ServiceProxy(
            "/waypoint_editor/start_navigation", Trigger)
        self.pause_route_service = rospy.ServiceProxy(
            "/waypoint_editor/pause_navigation", Trigger)
        self.resume_route_service = rospy.ServiceProxy(
            "/waypoint_editor/resume_navigation", Trigger)
        self.stop_route_service = rospy.ServiceProxy(
            "/waypoint_editor/stop_navigation", Trigger)
        self.person_service = rospy.ServiceProxy("/recognize_person", detect)
        self.plate_service = rospy.ServiceProxy("/recognize_plate", detect)
        self.signal_service = rospy.ServiceProxy(
            "/recognize_traffic_light", detect)

        rospy.loginfo("等待 waypoint_editor 导航服务...")
        rospy.wait_for_service("/waypoint_editor/start_navigation")
        rospy.wait_for_service("/waypoint_editor/pause_navigation")
        rospy.wait_for_service("/waypoint_editor/resume_navigation")
        rospy.wait_for_service("/waypoint_editor/stop_navigation")

        rospy.loginfo("等待识别服务...")
        rospy.wait_for_service("/recognize_person")
        rospy.wait_for_service("/recognize_plate")
        rospy.wait_for_service("/recognize_traffic_light")

        rospy.Subscriber(
            "/move_base/status", GoalStatusArray,
            self.move_base_status_callback, queue_size=1)
        rospy.Subscriber(
            "/waypoint_editor/navigation_index",
            Int32,
            lambda message: setattr(self, "route_cursor", message.data),
            queue_size=10)
        rospy.Subscriber(
            "/waypoint_editor/navigation_status",
            String,
            lambda message: setattr(self, "route_state", message.data.strip().upper()),
            queue_size=10)
        rospy.Subscriber(
            "/waypoint_editor/waypoints_path",
            Path,
            self.waypoints_callback,
            queue_size=1)
        rospy.Subscriber(
            rospy.get_param("~odom_topic", "/odom"),
            Odometry,
            self.odom_callback,
            queue_size=10)

        rospy.loginfo("任务控制器已启动")

    def _get_waypoint_ids(self, param_name, default):
        """把界面的航点编号转成从零开始的内部索引，并去掉重复配置。"""
        configured = rospy.get_param(param_name, default)
        if not isinstance(configured, (list, tuple)):
            configured = default

        waypoint_ids = []
        for waypoint_id in configured:
            try:
                waypoint_id = int(waypoint_id)
            except (TypeError, ValueError):
                continue
            point_index = waypoint_id - 1
            if point_index >= 0 and point_index not in waypoint_ids:
                waypoint_ids.append(point_index)
        return waypoint_ids

    def odom_callback(self, message):
        # 判断任务距离前先把里程计位置转换到 map，保持与航点坐标一致。
        map_pose = PoseStamped()
        map_pose.header.frame_id = message.header.frame_id
        map_pose.header.stamp = rospy.Time(0)
        map_pose.pose = message.pose.pose
        if not map_pose.header.frame_id:
            self.robot_map_position = None
            rospy.logwarn_throttle(5.0, "里程计缺少坐标系，暂不触发识别任务")
            return
        if map_pose.header.frame_id != self.route_frame:
            try:
                map_pose = self.pose_transformer.transformPose(self.route_frame, map_pose)
            except (tf.LookupException, tf.ConnectivityException,
                    tf.ExtrapolationException) as exc:
                self.robot_map_position = None
                return
        position = map_pose.pose.position
        self.robot_map_position = (position.x, position.y)

        orientation = map_pose.pose.orientation
        heading_sine_term = 2.0 * (orientation.w * orientation.z + orientation.x * orientation.y)
        heading_cosine_term = 1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z)
        self.robot_heading = math.atan2(heading_sine_term, heading_cosine_term)

    def waypoints_callback(self, message):
        waypoint_frame = message.header.frame_id or "map"
        if waypoint_frame != self.route_frame:
            self.robot_map_position = None
            self.route_frame = waypoint_frame
        self.route_pose_messages = list(message.poses)
        self.route_positions = [
            (map_pose.pose.position.x, map_pose.pose.position.y)
            for map_pose in message.poses
        ]

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def clamp(self, value, min_value, max_value):
        return max(min_value, min(max_value, value))

    def wait_for_yaw(self):
        loop_rate = rospy.Rate(20)
        wait_attempts = 0
        while not rospy.is_shutdown() and self.robot_heading is None and wait_attempts < 60:
            loop_rate.sleep()
            wait_attempts += 1
        return self.robot_heading is not None

    def wait_for_target_yaw(self, desired_heading_deg):
        """使用里程计反馈确认车体已转到要求的观察方向。"""
        if desired_heading_deg is None or not self.wait_for_yaw():
            return False

        desired_heading_rad = math.radians(
            self.normalize_degrees(float(desired_heading_deg)))
        tolerance = math.radians(getattr(self, "heading_tolerance_deg", 2.0))
        verify_timeout = max(0.0, float(
            getattr(self, "heading_check_timeout", 2.0)))
        rate_hz = 20.0
        max_wait_count = max(1, int(math.ceil(verify_timeout * rate_hz)))

        if (abs(self.normalize_angle(desired_heading_rad - self.robot_heading))
                <= tolerance):
            return True

        loop_rate = rospy.Rate(rate_hz)

        for _ in range(max_wait_count + 1):
            if (self.robot_heading is not None and
                    abs(self.normalize_angle(desired_heading_rad - self.robot_heading))
                    <= tolerance):
                return True
            if rospy.is_shutdown():
                break
            loop_rate.sleep()

        current_yaw_deg = (
            "unknown" if self.robot_heading is None else
            "%.1f" % math.degrees(self.robot_heading))
        rospy.logwarn(
            "等待机器人恢复到目标朝向 %.1f 度超时，当前朝向为 %s 度",
            math.degrees(desired_heading_rad), current_yaw_deg)
        return False

    def normalize_degrees(self, angle_deg):
        while angle_deg > 180:
            angle_deg -= 360
        while angle_deg <= -180:
            angle_deg += 360
        return angle_deg

    def offset_yaw_deg(self, yaw_deg, offset_deg):
        """将目标观察角度转换为统一的绝对朝向表达。"""
        if yaw_deg is None:
            return None
        return self.normalize_degrees(yaw_deg + offset_deg)

    def snap_axis_yaw_deg(self, yaw_deg):
        yaw_deg = self.normalize_degrees(yaw_deg)
        axis_candidates = [0, 90, 180, -90]
        return min(
            axis_candidates,
            key=lambda candidate: abs(self.normalize_degrees(yaw_deg - candidate)))

    def get_waypoint_yaw_deg(self, point_index):
        if (point_index < 0 or
                point_index >= len(self.route_positions) or
                point_index >= len(self.route_pose_messages)):
            rospy.logerr("航点 %d 缺少姿态数据", point_index + 1)
            return None

        waypoint_path_pose = self.route_pose_messages[point_index]
        orientation = waypoint_path_pose.pose.orientation
        heading_sine_term = 2.0 * (orientation.w * orientation.z + orientation.x * orientation.y)
        heading_cosine_term = 1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z)
        route_heading_deg = math.degrees(math.atan2(heading_sine_term, heading_cosine_term))
        return int(self.snap_axis_yaw_deg(route_heading_deg))

    def rotate_to_yaw(self, desired_heading_deg):
        if desired_heading_deg is None:
            return

        if not self.wait_for_yaw():
            return

        max_speed = abs(self.turn_speed_limit)
        min_speed = abs(self.turn_minimum_speed)
        final_min_speed = abs(self.turn_final_minimum_speed)
        if max_speed < 1e-3:
            return

        desired_heading_deg = int(round(self.normalize_degrees(desired_heading_deg)))
        desired_heading_rad = math.radians(desired_heading_deg)
        tolerance = math.radians(self.heading_tolerance_deg)
        slowdown_error = math.radians(self.turn_slowdown_angle_deg)
        

        loop_rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            error = self.normalize_angle(desired_heading_rad - self.robot_heading)
            if abs(error) <= tolerance:
                break

            current_max_speed = max_speed
            current_min_speed = min_speed
            if abs(error) <= slowdown_error:
                current_max_speed = max(final_min_speed, max_speed * 0.35)
                current_min_speed = final_min_speed

            angular_z = self.clamp(self.heading_proportional_gain * error, -current_max_speed, current_max_speed)
            if abs(angular_z) < current_min_speed and abs(error) > tolerance * 2.0:
                angular_z = current_min_speed if error > 0 else -current_min_speed

            velocity_command = Twist()
            velocity_command.angular.z = angular_z
            self.velocity_publisher.publish(velocity_command)
            loop_rate.sleep()

        self.velocity_publisher.publish(Twist())
        rospy.sleep(self.turn_settle_seconds)

    def move_base_status_callback(self, message):
        """缓存 action 的活动状态及更新次数，用于区分取消前后的消息。"""
        running_states = (GoalStatus.PENDING, GoalStatus.ACTIVE,
                          GoalStatus.PREEMPTING, GoalStatus.RECALLING)
        action_sequence = self.action_progress[0] + 1
        self.action_progress = (
            action_sequence, any(status.status in running_states for status in message.status_list))

    def stop_navigation_for_finish(self):
        """先等待导航 action 退出，再交由任务节点控制原地旋转。"""
        cancel_start_sequence = self.action_progress[0]
        try:
            service_reply = self.stop_route_service(TriggerRequest())
        except rospy.ServiceException as exc:
            rospy.logerr("停止最终航点导航服务调用失败：%s", exc)
            return False
        if not service_reply.success:
            rospy.logerr("停止最终航点导航失败：%s", service_reply.message)
            return False

        # stop 服务发出取消请求后，action 不一定立即结束。
        # 等待取消后的新状态退出所有活动阶段，
        # 确保 move_base 不再与任务节点同时发布运动指令。
        loop_rate = rospy.Rate(20)
        for _ in range(100):
            self.velocity_publisher.publish(Twist())
            action_sequence, action_is_active = self.action_progress
            if action_sequence > cancel_start_sequence and not action_is_active:
                return True
            if rospy.is_shutdown():
                return False
            loop_rate.sleep()
        rospy.logerr("等待 move_base 取消完成超时，不执行终点旋转")
        return False

    def finish_at_last_waypoint(self):
        """导航停止后用现有朝向闭环将车体恢复到零度。"""
        if self.finish_completed:
            return True

        if not self.stop_navigation_for_finish():
            return False

        # 红绿灯观察采用配置的固定绝对方向，
        # 闭环转向完成后再次检查实际角度，输入参数以度为单位。
        desired_heading_deg = 0
        self.rotate_to_yaw(desired_heading_deg)
        if not self.wait_for_target_yaw(desired_heading_deg):
            rospy.logerr("最后一个航点未达到固定朝向 0 度，任务未完成")
            return False
        self.finish_completed = True
        self.velocity_publisher.publish(Twist())
        return True
   

    def pause_navigation(self):
        # 编辑器可能先报告终点 FINISHED，
        # 已到位的识别任务仍应完成，而不要求存在可取消的导航目标。
        if self.route_state in ("PAUSED", "FINISHED"):
            return True
        if self.route_state != "FOLLOWING":
            return False

        try:
            pause_reply = self.pause_route_service(TriggerRequest())
        except rospy.ServiceException as exc:
            rospy.logerr("暂停导航服务调用失败：%s", exc)
            return False
        if not pause_reply.success:
            rospy.logerr("暂停导航失败：%s", pause_reply.message)
            return False

        wait_attempts = 0
        while not rospy.is_shutdown() and self.route_state != "PAUSED" and wait_attempts < 50:
            rospy.sleep(0.1)
            wait_attempts += 1

        return self.route_state == "PAUSED"

    def resume_navigation(self):
        # 导航已结束时不再重发目标，保留终点任务的执行结果。
        if self.route_state in ("FOLLOWING", "FINISHED"):
            return True
        if self.route_state != "PAUSED":
            rospy.logerr("导航当前状态为 %s，无法恢复", self.route_state)
            return False

        try:
            resume_reply = self.resume_route_service(TriggerRequest())
        except rospy.ServiceException as exc:
            rospy.logerr("恢复导航服务调用失败：%s", exc)
            return False
        if not resume_reply.success:
            rospy.logerr("恢复导航失败：%s", resume_reply.message)
            return False

        wait_attempts = 0
        while (not rospy.is_shutdown() and
               self.route_state != "FOLLOWING" and wait_attempts < 50):
            rospy.sleep(0.1)
            wait_attempts += 1
        return self.route_state == "FOLLOWING"

    def parse_counts(self, detection_text):
        community_count = 0
        non_community_count = 0
        if not detection_text:
            return community_count, non_community_count

        for item in detection_text.split(','):
            item = item.strip()
            if ':' not in item:
                continue

            key, value = item.split(':', 1)
            key = key.strip().lower()
            try:
                count = int(value.strip())
            except ValueError:
                continue

            if key == 'community':
                community_count += count
            elif key == 'non-community':
                non_community_count += count

        return community_count, non_community_count

    def record_person_result(self, street_name, detection_text):
        community_count, non_community_count = self.parse_counts(detection_text)
        detected_people = community_count + non_community_count
        self.recognized_person_total += detected_people
        self.people_per_street[street_name] += detected_people
        self.visitors_per_street[street_name] += non_community_count
        rospy.loginfo(
            "%s 街检测到 %d 人，其中社区人员 %d 人，非社区人员 %d 人。",
            street_name, detected_people, community_count, non_community_count)

    def log_person_summary(self):
        rospy.loginfo(
            "共检测到 %d 人；其中 A 街总人数 %d 人，B 街总人数 %d 人；"
            "发现 A 街非社区人员 %d 人，B 街非社区人员 %d 人",
            self.recognized_person_total,
            self.people_per_street["A"],
            self.people_per_street["B"],
            self.visitors_per_street["A"],
            self.visitors_per_street["B"])

    def is_near_waypoint(self, point_index):
        # 以 map 中的实际距离确认到位，避免仅凭提前推进的 route_cursor 触发识别。
        if self.robot_map_position is None:
            return False
        if point_index < 0 or point_index >= len(self.route_positions):
            return False

        robot_position_x, robot_position_y = self.robot_map_position
        target_position_x, target_position_y = self.route_positions[point_index]
        distance = math.hypot(target_position_x - robot_position_x, target_position_y - robot_position_y)
        return distance <= self.task_position_tolerance

    def check_traffic_light(self, point_number):
        try:
            response = self.signal_service(detectRequest(detect_flag=4))
        except rospy.ServiceException as exc:
            rospy.logerr("红绿灯识别失败：%s", exc)
            return False

        state = (response.result or "").strip().lower() or "unknown"
        rospy.loginfo("航点 %d 红绿灯识别结果：%s", point_number, state)
        if state != "red":
            return True

        rospy.loginfo("航点 %d 检测到红灯，暂停导航", point_number)
        if not self.pause_navigation():
            return False

        loop_rate = rospy.Rate(2)
        while not rospy.is_shutdown():
            # 等红灯期间持续发送零速度，保持停车状态。
            self.velocity_publisher.publish(Twist())
            try:
                response = self.signal_service(detectRequest(detect_flag=4))
            except rospy.ServiceException as exc:
                rospy.logwarn_throttle(5.0, "红绿灯识别失败：%s", exc)
                loop_rate.sleep()
                continue

            state = (response.result or "").strip().lower() or "unknown"
            if state in ("green", "yellow"):
                rospy.loginfo(
                    "航点 %d 检测到 %s，恢复导航", point_number, state)
                return self.resume_navigation()
            loop_rate.sleep()
        return False

    def run_person_task(self, point_index):
        """到达人物任务点后完成观察转向、识别及可选的补充检查。"""
        point_number = point_index + 1
        if not self.pause_navigation():
            return False

        try:
            desired_heading_deg = self.get_waypoint_yaw_deg(point_index)
            if desired_heading_deg is None:
                self.resume_navigation()
                return False

            if point_number == 6:
                # 先向一侧转 90 度识别，再转到对侧获取另一张任务图像。
                first_yaw_deg = int(round(
                    self.normalize_degrees(desired_heading_deg)))
                opposite_yaw_deg = int(round(
                    self.normalize_degrees(first_yaw_deg + 180)))
                self.rotate_to_yaw(first_yaw_deg)
                first_result = self.person_service(detectRequest(detect_flag=1))
                self.record_person_result("A", first_result.result)
                self.rotate_to_yaw(opposite_yaw_deg)
                second_result = self.person_service(detectRequest(detect_flag=2))
                self.record_person_result("B", second_result.result)
            elif point_number == 8:
                # 航点 8 的人物任务完成后，采用预定的灯面观察方向，
                # 统一恢复到约 90 度，不从转向前的瞬时角度推算。
                traffic_light_yaw_rad = 1.57
                # rotate_to_yaw 接收角度值，90 度对应约 1.57 rad。
                traffic_light_yaw_deg = 90
                if not self.wait_for_yaw():
                    self.resume_navigation()
                    return False
                self.rotate_to_yaw(desired_heading_deg)
                service_reply = self.person_service(detectRequest(detect_flag=1))
                self.record_person_result("B", service_reply.result)
                self.rotate_to_yaw(traffic_light_yaw_deg)
                if not self.wait_for_target_yaw(traffic_light_yaw_deg):
                    rospy.logerr(
                        "航点 %d 未恢复到固定朝向 %.2f rad，跳过红绿灯识别",
                        point_number, traffic_light_yaw_rad)
                    self.resume_navigation()
                    return False
                if not self.check_traffic_light(point_number):
                    self.resume_navigation()
                    return False
            else:
                self.rotate_to_yaw(desired_heading_deg)
                service_reply = self.person_service(detectRequest(detect_flag=1))
                street_name = "A" if point_number in (2, 4) else "B"
                self.record_person_result(street_name, service_reply.result)
        except rospy.ServiceException as exc:
            rospy.logerr("行人识别服务调用失败：%s", exc)
            self.resume_navigation()
            return False

        return self.resume_navigation()

    def run_plate_task(self, point_index):
        """在车牌任务点设置观察方向，并获取该位置的识别结果。"""
        point_number = point_index + 1
        if not self.pause_navigation():
            return False

        try:
            # ID 10 识别时朝向约 180 度，即 3.14 rad。
            if point_number == 10:
                self.rotate_to_yaw(180)
            else:
                desired_heading_deg = self.get_waypoint_yaw_deg(point_index)
                if desired_heading_deg is None:
                    self.resume_navigation()
                    return False
                self.rotate_to_yaw(desired_heading_deg)
            service_reply = self.plate_service(detectRequest(detect_flag=3))
        except rospy.ServiceException as exc:
            rospy.logerr("车牌识别服务调用失败：%s", exc)
            self.resume_navigation()
            return False

        plate_number = service_reply.result.strip() if service_reply.result else ""
        if not plate_number or plate_number.startswith(("RECOGNITION_FAILED", "ERROR:")):
            reason = plate_number.partition(":")[2].strip() or "未返回有效车牌识别结果"
            rospy.logwarn("车牌识别失败：%s", reason)
        else:
            rospy.loginfo("车牌号为 %s。", plate_number)
        return self.resume_navigation()

    def _run_pending_tasks(self, scheduled_task_points, finished_task_points, task_callback):
        """按进度、距离和完成标记筛选任务，任一任务失败就中止本轮调度。"""
        for point_index in scheduled_task_points:
            if (point_index not in finished_task_points and
                    self.route_cursor >= point_index and
                    self.is_near_waypoint(point_index)):
                if not task_callback(point_index):
                    return False
                finished_task_points.add(point_index)
        return True

    def run(self):
        loop_rate = rospy.Rate(10)

        self.route_cursor = -1
        self.return_to_finish_allowed = False
        try:
            start_reply = self.start_route_service(TriggerRequest())
        except rospy.ServiceException as exc:
            rospy.logerr("启动航点导航服务调用失败：%s", exc)
            return
        if not start_reply.success:
            rospy.logerr("启动航点导航失败：%s", start_reply.message)
            return

        rospy.loginfo("导航已启动")

        while not rospy.is_shutdown():
            if self.route_state == "ERROR":
                rospy.logerr("导航进入错误状态")
                return

            # 按红绿灯、人物、车牌顺序调度；灯态调用使用从 1 开始的 ID。
            task_groups = (
                (self.traffic_light_waypoints, self.completed_traffic_light_waypoints,
                 lambda index: self.check_traffic_light(index + 1)),
                (self.person_waypoints, self.completed_person_waypoints,
                 self.run_person_task),
                (self.plate_waypoints, self.completed_plate_waypoints,
                 self.run_plate_task))
            for scheduled_task_points, finished_task_points, task_callback in task_groups:
                if not self._run_pending_tasks(
                        scheduled_task_points, finished_task_points, task_callback):
                    return

            # 终点收尾依据实际距离容差，
            # 满足到位条件后接管结束动作，不依赖最后一个 action 返回 SUCCEEDED。
            last_waypoint_index = len(self.route_positions) - 1
            # 起终点可能重合，航点索引也可能提前推进，
            # 因此先确认已驶离终点区域，再允许本次回到终点时结束任务。
            if (last_waypoint_index >= 0 and
                    self.robot_map_position is not None and
                    self.route_state == "FOLLOWING"):
                final_x, final_y = self.route_positions[last_waypoint_index]
                robot_position_x, robot_position_y = self.robot_map_position
                if math.hypot(final_x - robot_position_x, final_y - robot_position_y) > max(
                        0.3, self.task_position_tolerance * 2.0):
                    self.return_to_finish_allowed = True
            if (last_waypoint_index >= 0 and
                    self.return_to_finish_allowed and
                    self.route_cursor >= last_waypoint_index and
                    self.is_near_waypoint(last_waypoint_index)):
                if not self.finish_at_last_waypoint():
                    return
                rospy.loginfo("全部导航和视觉任务完成")
                self.log_person_summary()
                return

            # 收到 FINISHED 后仍先处理已到位的视觉任务，
            # 全部任务检查完成才退出任务控制循环。
            if self.route_state == "FINISHED" and self.return_to_finish_allowed:
                if not self.finish_at_last_waypoint():
                    return
                all_tasks_done = (
                    len(self.completed_traffic_light_waypoints) ==
                    len(self.traffic_light_waypoints) and
                    len(self.completed_person_waypoints) ==
                    len(self.person_waypoints) and
                    len(self.completed_plate_waypoints) ==
                    len(self.plate_waypoints))
                if all_tasks_done:
                    rospy.loginfo("全部导航和视觉任务完成")
                    self.log_person_summary()
                else:
                    rospy.logwarn("导航已结束，但仍有视觉任务未完成")

                return

            loop_rate.sleep()

    def shutdown(self):
        try:
            if self.route_state in ["FOLLOWING", "PAUSED"]:
                self.stop_route_service(TriggerRequest())
        except rospy.ServiceException:
            pass

        self.velocity_publisher.publish(Twist())
        rospy.sleep(0.5)


if __name__ == '__main__':
    try:
        MissionController().run()
    except rospy.ROSInterruptException:
        rospy.loginfo("任务结束")
