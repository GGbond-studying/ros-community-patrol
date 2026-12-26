#!/usr/bin/env python3

import rospy
import cv2
import threading
import os

from ultralytics import YOLO
from cv_bridge import CvBridge
from rostopic import get_topic_type
from robot_navigation.srv import detect, detectRequest, detectResponse
from sensor_msgs.msg import Image, CompressedImage
from yolo_ros.msg import BoundingBox, BoundingBoxes
from std_msgs.msg import Header

class YoloDetector:
    def __init__(self):
        # 读取节点的 ROS 参数，保留已配置的推理选项。
        weights_path = rospy.get_param("~weights")
        self.confidence_threshold = rospy.get_param("~confidence_threshold", 0.45)
        self.overlap_threshold = rospy.get_param("~iou_threshold", 0.5)
        self.agnostic_nms = rospy.get_param("~agnostic_nms", True)
        self.max_detection_count = rospy.get_param("~maximum_detections", 300)
        self.class_filter = rospy.get_param("~classes", None) # 类别编号列表；None 表示不额外限制检测类别。
        self.inference_device = str(rospy.get_param("~device", "cpu")) # 推理设备可选 cpu 或 GPU 编号字符串。
        self.input_image_size = rospy.get_param("~inference_size", 640)
        
        # 检测框绘制与结果显示设置。
        self.show_preview = rospy.get_param("~view_image", True)
        self.publish_annotations = rospy.get_param("~publish_image", True)
        self.annotation_line_width = rospy.get_param("~line_thickness", 2)
        
        # 从配置的权重路径创建 YOLO 推理对象。
        try:
            self.person_model = YOLO(weights_path)
            self.person_model.to(self.inference_device)
            rospy.loginfo("YOLO model loaded successfully from %s", weights_path)
        except Exception as e:
            rospy.logerr(f"Error loading YOLO model: {e}")
            rospy.signal_shutdown(f"Error loading YOLO model: {e}")
            return
            
        # 准备结果输出目录以及相机帧缓存。
        self.result_directory = rospy.get_param(
            "~save_dir", os.path.join(
                os.path.expanduser("~"), ".ros",
                "smart-community-competition", "pic"))
        self.cached_camera_frame = None
        self.cached_frame_header = Header()
        self.camera_frame_lock = threading.Lock()
        self.saved_result_count = 0
        
        self.image_converter = CvBridge()

        # 按输入图像类型订阅相机话题。
        input_image_topic = rospy.get_param("~input_image_topic", "/camera/color/image_raw")
        input_image_type, _, _ = get_topic_type(input_image_topic, blocking=True)
        self.use_compressed_images = "CompressedImage" in input_image_type

        image_message_type = CompressedImage if self.use_compressed_images else Image
        self.camera_subscriber = rospy.Subscriber(
            input_image_topic, image_message_type, self.image_callback, queue_size=1
        )
        
        # 创建检测框和标注图像的发布器。
        self.detections_publisher = rospy.Publisher(
            rospy.get_param("~output_topic", "/yolo/detections"), BoundingBoxes, queue_size=10
        )
        if self.publish_annotations:
            self.annotated_image_publisher = rospy.Publisher(
                rospy.get_param("~output_image_topic", "/yolo/detection_image"), Image, queue_size=10
            )

        # 注册按需执行人物识别的服务。
        self.recognition_service = rospy.Service('/recognize_person', detect, self.detect_callback)
        rospy.loginfo("YOLO Detector Service '/recognize_person' is ready.")

    def image_callback(self, message):
        """缓存最新相机帧及其 Header，供服务请求使用。"""
        try:
            if self.use_compressed_images:
                bgr_frame = self.image_converter.compressed_imgmsg_to_cv2(message, "bgr8")
            else:
                bgr_frame = self.image_converter.imgmsg_to_cv2(message, "bgr8")
            
            with self.camera_frame_lock:
                self.cached_camera_frame = bgr_frame.copy()
                self.cached_frame_header = message.header
                
            if self.show_preview:
                # 相机回调只显示输入帧，识别框在服务完成推理后显示。
                cv2.imshow("YOLO Live View", bgr_frame)
                cv2.waitKey(1)

        except Exception as e:
            rospy.logerr(f"Image conversion error: {str(e)}")

    def detect_callback(self, request):
        """取当前帧执行 YOLO 推理，发布检测框并返回各类别计数。"""
        if request.detect_flag in (1, 2):
            rospy.loginfo("Received detection request, starting YOLO inference...")
            
            # 加锁获取本次识别使用的相机帧副本。
            with self.camera_frame_lock:
                if self.cached_camera_frame is not None:
                    inference_frame = self.cached_camera_frame.copy()
                    frame_header = self.cached_frame_header
                else:
                    rospy.logwarn("No image available for detection.")
                    return detectResponse("ERROR: No image available")

            # 用缓存帧和现有参数调用 Ultralytics 推理。
            prediction_batch = self.person_model(
                inference_frame,
                conf=self.confidence_threshold,
                iou=self.overlap_threshold,
                agnostic_nms=self.agnostic_nms,
                imgsz=self.input_image_size,
                classes=self.class_filter,
                max_det=self.max_detection_count,
                verbose=False
            )
            
            frame_predictions = prediction_batch[0]

            # 把模型输出转换为 ROS BoundingBoxes 结果。
            detections_message = BoundingBoxes()
            detections_message.header = frame_header
            detections_message.image_header = frame_header

            # 建立类别计数字典，统计本帧保留下来的检测框。
            people_by_class = {}

            if len(frame_predictions.boxes) > 0:
                rospy.loginfo(f"Detected {len(frame_predictions.boxes)} objects.")
                for box in frame_predictions.boxes:
                    detection_box_message = BoundingBox()
                    
                    class_id = int(box.cls.item())
                    class_name = self.person_model.names[class_id]
                    
                    # 每个检测框计入其预测类别一次。
                    people_by_class[class_name] = people_by_class.get(class_name, 0) + 1
                    
                    box_coordinates = box.xyxy.cpu().numpy().flatten().astype(int)
                    detection_confidence = box.conf.item()
                    
                    detection_box_message.Class = class_name
                    detection_box_message.probability = detection_confidence
                    detection_box_message.xmin = box_coordinates[0]
                    detection_box_message.ymin = box_coordinates[1]
                    detection_box_message.xmax = box_coordinates[2]
                    detection_box_message.ymax = box_coordinates[3]
                    
                    detections_message.bounding_boxes.append(detection_box_message)
            else:
                rospy.loginfo("No objects detected.")

            self.detections_publisher.publish(detections_message)

            # 绘制检测结果，按配置显示、保存或发布标注图像。
            annotated_frame = frame_predictions.plot(line_width=self.annotation_line_width)
            if not people_by_class:
                cv2.putText(annotated_frame, "No objects detected", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

            # 图片序号从节点启动后累加；再次启动时会覆盖同名文件。
            try:
                os.makedirs(self.result_directory, exist_ok=True)
                with self.camera_frame_lock:
                    self.saved_result_count += 1
                    result_number = self.saved_result_count
                result_filename = "person_%d.jpg" % result_number
                result_image_path = os.path.join(self.result_directory, result_filename)
                if not cv2.imwrite(result_image_path, annotated_frame):
                    raise OSError("cv2.imwrite returned False")
                rospy.loginfo("Detection result saved to: %s", result_image_path)
            except (OSError, cv2.error) as exc:
                rospy.logerr("Failed to save person result image: %s", exc)
            
            if self.publish_annotations:
                self.annotated_image_publisher.publish(self.image_converter.cv2_to_imgmsg(annotated_frame, "bgr8"))

            if self.show_preview:
                cv2.imshow("YOLO Detection Result", annotated_frame)
                cv2.waitKey(1)
                
            # 将类别统计序列化为现有服务返回格式。
            # 输出示例：community:3, non-community:1；每项由类别名和数量组成。
            count_entries = [f"{cls}:{count}" for cls, count in people_by_class.items()]
            counts_text = ", ".join(sorted(count_entries)) # 按类别名排序，使返回字段顺序稳定。
            
            rospy.loginfo(f"Detection finished. Counts: {counts_text if counts_text else 'None'}")
            
            return detectResponse(counts_text)

if __name__ == "__main__":
    rospy.init_node("yolo_detector_node", anonymous=True)
    try:
        detector = YoloDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        # 节点退出时释放 OpenCV 创建的显示窗口。
        cv2.destroyAllWindows()
