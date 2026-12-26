#!/usr/bin/env python3
"""相机灯态识别节点：根据当前帧亮灯区域判断 red、yellow、green 或 unknown。

默认读取 /image_raw，并持续发布 /traffic_light/state。
/recognize_traffic_light 服务接受 detect_flag=4，返回一次灯态判断。
~roi 用于限制图像区域；~publish_debug 控制带检测框图像的发布。
HSV 范围及亮度、饱和度、面积阈值可通过 rqt_reconfigure 在线调整。
"""

import math
import os
import threading

import cv2
import rospy
from cv_bridge import CvBridge, CvBridgeError
from dynamic_reconfigure.server import Server
from sensor_msgs.msg import Image
from std_msgs.msg import String
from robot_navigation.srv import detect, detectResponse
from robot_navigation.cfg import TrafficLightConfig


# OpenCV 将色相编码为 0 至 179，红色需覆盖区间两端。
HUE_RANGES = {
    "red": ((0, 12), (170, 179)),
    "yellow": ((15, 40),),
    "green": ((42, 95),),
}
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))


def roi_bounds(width, height, roi):
    """把归一化图像区域换成像素边界，同时校验范围和面积。"""
    if not isinstance(roi, (list, tuple)) or len(roi) != 4:
        raise ValueError("roi must contain [x_min, y_min, x_max, y_max]")
    x_min, y_min, x_max, y_max = (float(value) for value in roi)
    if not all(math.isfinite(value) for value in (x_min, y_min, x_max, y_max)):
        raise ValueError("roi values must be finite")
    if not (0 <= x_min < x_max <= 1 and 0 <= y_min < y_max <= 1):
        raise ValueError("roi values must satisfy 0 <= min < max <= 1")
    return (int(x_min * width), int(y_min * height),
            max(1, math.ceil(x_max * width)), max(1, math.ceil(y_max * height)))


def largest_lamp(mask, min_pixels):
    """在掩膜中选择满足面积及形状要求的最大候选亮灯区域。"""
    count, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    best_area, best_box = 0, None
    for index in range(1, count):
        x, y, width, height, area = stats[index]
        if area < min_pixels or not 0.55 <= width / height <= 1.8:
            continue
        if area / (width * height) < 0.25:
            continue
        if area > best_area:
            best_area, best_box = int(area), (int(x), int(y), int(width), int(height))
    return best_area, best_box


def detect_light(frame, roi=(0, 0, 1, 1), min_pixels=12,
                 min_saturation=110, min_value=200, hue_ranges=None):
    """依据 HSV 候选返回灯色和原图中的检测框，无法确定时返回 unknown。"""
    if frame is None or frame.ndim != 3 or frame.shape[2] != 3:
        raise ValueError("frame must be a BGR image")
    if min_pixels < 1 or not 0 <= min_saturation <= 255 or not 0 <= min_value <= 255:
        raise ValueError("invalid HSV or min_pixels threshold")

    x_min, y_min, x_max, y_max = roi_bounds(frame.shape[1], frame.shape[0], roi)
    hsv = cv2.cvtColor(frame[y_min:y_max, x_min:x_max], cv2.COLOR_BGR2HSV)
    candidates = []
    for color, ranges in (hue_ranges or HUE_RANGES).items():
        mask = None
        for hue_min, hue_max in ranges:
            band = cv2.inRange(hsv, (hue_min, min_saturation, min_value),
                               (hue_max, 255, 255))
            mask = band if mask is None else cv2.bitwise_or(mask, band)
        # 闭运算连接同一灯面的分散亮点，保留远处的小面积候选。
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
        area, box = largest_lamp(mask, min_pixels)
        if box is not None:
            x, y, width, height = box
            candidates.append((area, color, (x + x_min, y + y_min, width, height)))

    if not candidates:
        return "unknown", None
    candidates.sort(reverse=True)
    # 候选颜色面积相近时不作确定判断，减少灯面反光带来的误判。
    if len(candidates) > 1 and candidates[1][0] >= candidates[0][0] * 0.8:
        return "unknown", None
    _, color, box = candidates[0]
    return color, box


def annotate_light_frame(frame, state, box):
    """在图像副本上统一绘制灯色与边框，供保存和调试发布使用。"""
    if box is not None:
        x, y, width, height = box
        cv2.rectangle(frame, (x, y), (x + width, y + height), (0, 255, 255), 2)
    cv2.putText(frame, state, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                0.8, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(frame, state, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                0.8, (0, 255, 255), 2, cv2.LINE_AA)


class TrafficLightDetector:
    """管理相机订阅、逐帧灯态发布及按需识别服务。"""

    def __init__(self):
        self.image_converter = CvBridge()
        self.cached_camera_frame = None
        self.camera_frame_lock = threading.Lock()
        self.saved_result_count = 0
        # 重复红灯轮询只保存等待开始的那张图像。
        self._red_wait_image_saved = False
        self.result_directory = rospy.get_param(
            "~save_dir", os.path.expanduser("~/.ros/smart-community-competition/pic"))
        self.recognition_roi = rospy.get_param("~roi", [0, 0, 1, 1])
        roi_bounds(640, 480, self.recognition_roi)
        self.minimum_lamp_pixels = int(rospy.get_param("~min_pixels", 12))
        self.minimum_saturation = int(rospy.get_param("~min_saturation", 110))
        self.minimum_brightness = int(rospy.get_param("~min_value", 200))
        self.active_hue_ranges = {color: tuple(ranges) for color, ranges in HUE_RANGES.items()}
        if (self.minimum_lamp_pixels < 1 or not 0 <= self.minimum_saturation <= 255 or
                not 0 <= self.minimum_brightness <= 255):
            raise ValueError("invalid HSV or min_pixels threshold")

        # 动态回调和识别线程共享阈值，读取与更新都使用同一把锁。
        self.threshold_lock = threading.Lock()
        self.threshold_server = Server(TrafficLightConfig, self.reconfigure_callback)

        image_topic = rospy.get_param("~image_topic", "/image_raw")
        state_topic = rospy.get_param("~state_topic", "/traffic_light/state")
        self.light_state_publisher = rospy.Publisher(state_topic, String, queue_size=1)
        self.debug_image_publisher = None
        if rospy.get_param("~publish_debug", False):
            debug_topic = rospy.get_param("~debug_image_topic",
                                          "/traffic_light/debug_image")
            self.debug_image_publisher = rospy.Publisher(debug_topic, Image, queue_size=1)
        self.camera_subscriber = rospy.Subscriber(image_topic, Image, self.image_callback,
                                          queue_size=1, buff_size=2 ** 22)
        self.recognition_service = rospy.Service("/recognize_traffic_light", detect,
                                     self.handle_recognition)
        rospy.loginfo("Traffic light detector: %s -> %s", image_topic, state_topic)

    def reconfigure_callback(self, config, _level):
        """接收动态配置，并将当前阈值同步到 ROS 参数服务器。"""
        hue_ranges = {
            "red": ((config["red_hue_min"], config["red_hue_max"]),
                    (config["red_wrap_hue_min"], config["red_wrap_hue_max"])),
            "yellow": ((config["yellow_hue_min"], config["yellow_hue_max"]),),
            "green": ((config["green_hue_min"], config["green_hue_max"]),),
        }
        with self.threshold_lock:
            self.minimum_lamp_pixels = int(config["min_pixels"])
            self.minimum_saturation = int(config["min_saturation"])
            self.minimum_brightness = int(config["min_value"])
            self.active_hue_ranges = hue_ranges
        return config

    def _detection_parameters(self):
        """在锁内取得完整阈值快照，保证本帧使用一致的配置。"""
        threshold_guard = getattr(self, "threshold_lock", None)
        if threshold_guard is None:  # 为离线测试构造的节点提供缺省配置。
            return (self.recognition_roi, self.minimum_lamp_pixels, self.minimum_saturation,
                    self.minimum_brightness, getattr(self, "active_hue_ranges", HUE_RANGES))
        with threshold_guard:
            return (self.recognition_roi, self.minimum_lamp_pixels, self.minimum_saturation,
                    self.minimum_brightness, self.active_hue_ranges)

    def handle_recognition(self, request):
        if request.detect_flag != 4:
            return detectResponse("UNSUPPORTED_FLAG")

        with self.camera_frame_lock:
            frame = None if self.cached_camera_frame is None else self.cached_camera_frame.copy()
        if frame is None:
            return detectResponse("unknown")

        try:
            frame_thresholds = self._detection_parameters()
            light_state, lamp_bounds = detect_light(frame, *frame_thresholds)
        except (cv2.error, ValueError) as exc:
            rospy.logwarn_throttle(5.0, "Traffic light recognition failed: %s", exc)
            return detectResponse("unknown")

        # 同一红灯等待序列中的多次服务请求共用首帧保存标记。
        with self.camera_frame_lock:
            already_saved_red_frame = getattr(self, "_red_wait_image_saved", False)
            should_save_image = not already_saved_red_frame
            if light_state == "red":
                self._red_wait_image_saved = True
            else:
                # 检测到绿灯或黄灯后清除等待标记，下一次请求可重新保存图像。
                self._red_wait_image_saved = False
                if already_saved_red_frame:
                    should_save_image = False

        annotate_light_frame(frame, light_state, lamp_bounds)
        if should_save_image:
            try:
                os.makedirs(self.result_directory, exist_ok=True)
                with self.camera_frame_lock:
                    self.saved_result_count += 1
                    result_number = self.saved_result_count
                result_image_path = os.path.join(
                    self.result_directory, "traffic_light_%d.jpg" % result_number)
                if not cv2.imwrite(result_image_path, frame):
                    raise OSError("cv2.imwrite returned False")
                rospy.loginfo("Traffic light result saved to: %s", result_image_path)
            except (OSError, cv2.error) as exc:
                rospy.logerr("Failed to save traffic light result image: %s", exc)
        return detectResponse(light_state)

    def image_callback(self, message):
        """每帧转换一次 HSV 并更新灯态，处理失败时显式发布 unknown。"""
        try:
            frame = self.image_converter.imgmsg_to_cv2(message, desired_encoding="bgr8")
            frame_thresholds = self._detection_parameters()
            light_state, lamp_bounds = detect_light(frame, *frame_thresholds)
            with self.camera_frame_lock:
                self.cached_camera_frame = frame.copy()
        except (CvBridgeError, cv2.error, ValueError) as exc:
            rospy.logwarn_throttle(5.0, "Traffic light image failed: %s", exc)
            with self.camera_frame_lock:
                self.cached_camera_frame = None
            self.light_state_publisher.publish(String(data="unknown"))
            return

        self.light_state_publisher.publish(String(data=light_state))
        if self.debug_image_publisher is not None and self.debug_image_publisher.get_num_connections():
            try:
                debug_frame = frame.copy()
                annotate_light_frame(debug_frame, light_state, lamp_bounds)
                debug_message = self.image_converter.cv2_to_imgmsg(debug_frame, encoding="bgr8")
                debug_message.header = message.header
                self.debug_image_publisher.publish(debug_message)
            except (CvBridgeError, cv2.error) as exc:
                rospy.logwarn_throttle(5.0, "Traffic light debug image failed: %s", exc)


if __name__ == "__main__":
    rospy.init_node("traffic_light_detector")
    try:
        TrafficLightDetector()
    except ValueError as exc:
        rospy.logfatal("Traffic light detector configuration failed: %s", exc)
        raise SystemExit(1)
    rospy.spin()
