#!/usr/bin/env python3

import rospy
import cv2
import base64
import requests
import threading
import os
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from robot_navigation.srv import detect, detectResponse
from PIL import Image as PILImage, ImageDraw, ImageFont 
# 凭据从环境变量读取，源码只保存接口地址。


API_KEY = os.environ.get("BAIDU_OCR_API_KEY", "")
SECRET_KEY = os.environ.get("BAIDU_OCR_SECRET_KEY", "")
ACCESS_TOKEN_URL = "https://aip.baidubce.com/oauth/2.0/token"
PLATE_API_URL = "https://aip.baidubce.com/rest/2.0/ocr/v1/license_plate"

# 车牌中文标注的字体设置。
# 默认字体应包含中文字形；~font_path 可指定其他可用字体。
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONT_SIZE = 20

class PlateRecognizer:
    def __init__(self):
        rospy.init_node('plate_recognition_service')
        self.annotation_font = self.load_font()
        
        # 注册车牌识别服务入口。
        self.recognition_service = rospy.Service('/recognize_plate', detect, self.handle_recognition)
        
        # 接收相机帧，并建立供识别服务读取的缓存。
        self.image_converter = CvBridge()
        self.cached_camera_frame = None
        self.camera_frame_lock = threading.Lock()
        self.saved_result_count = 0
        self.camera_subscriber = rospy.Subscriber("/image_raw", Image, self.image_callback)
        # 发布带车牌边界和号码的识别图像。
        self.annotated_image_publisher = rospy.Publisher("/recognized_image", Image, queue_size=1)
        self.result_directory = rospy.get_param(
            '~save_dir', os.path.expanduser('~/.ros/smart-community-competition/pic'))
        # 节点初始化时先完成 OCR 授权。
        self.ocr_access_token = self.get_access_token()
        if not self.ocr_access_token:
            rospy.logerr("Failed to obtain Baidu API access token. Check your API credentials.")
            rospy.signal_shutdown("API authentication failed")
            
        rospy.loginfo("Plate recognition service is ready")

    def load_font(self):
        """按候选顺序加载中文字体，优先采用节点配置的文件。"""
        configured_path = rospy.get_param('~font_path', FONT_PATH)
        candidates = [configured_path, FONT_PATH,
                      '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
                      '/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf']
        for candidate_font_path in dict.fromkeys(candidates):
            try:
                return ImageFont.truetype(candidate_font_path, FONT_SIZE)
            except (OSError, TypeError):
                continue
        rospy.logerr("No usable Chinese font found; plate text cannot be drawn.")
        return None

    def image_callback(self, message):
        """转换并缓存相机最近收到的一帧图像。"""
        try:
            # 将 ROS 图像统一转换为 OpenCV 使用的 BGR 通道顺序。
            bgr_frame = self.image_converter.imgmsg_to_cv2(message, "bgr8")
            with self.camera_frame_lock:
                self.cached_camera_frame = bgr_frame.copy() # 缓存持有独立副本，避免后续操作共享同一帧的数据缓冲。
        except Exception as e:
            rospy.logerr(f"Image conversion error: {str(e)}")

    def get_access_token(self):
        """用环境中的应用凭据申请百度 OCR 的访问令牌。"""
        oauth_parameters = {
            "grant_type": "client_credentials",
            "client_id": API_KEY,
            "client_secret": SECRET_KEY
        }
        try:
            http_response = requests.post(ACCESS_TOKEN_URL, params=oauth_parameters)
            http_response.raise_for_status()
            return http_response.json().get("access_token")
        except requests.exceptions.RequestException as e:
            rospy.logerr("Access token request failed (%s); credential-bearing URL omitted", type(e).__name__)
            return None

    def recognize_plate(self, bgr_frame):
        """发送当前帧到百度车牌接口，保留字符结果与顶点坐标供后续绘制。"""
        if bgr_frame is None:
            return None
            
        # 先编码为 JPEG，再转换成接口要求的 Base64 字符串。
        _, jpeg_buffer = cv2.imencode('.jpg', bgr_frame)
        encoded_image = base64.b64encode(jpeg_buffer).decode('utf-8')
        
        # 组合图像数据和访问令牌，作为识别请求的表单内容。
        ocr_payload = {
            'image': encoded_image,
            'access_token': self.ocr_access_token
        }
        headers = {'Content-Type': 'application/x-www-form-urlencoded'}
        
        try:
            http_response = requests.post(PLATE_API_URL, headers=headers, data=ocr_payload)
            http_response.raise_for_status()
            # 保留接口的结构化回复，由绘制步骤解析字符和位置。
            return http_response.json()
        except Exception as e:
            # 异常日志仅记录错误类型，不展开可能含令牌的请求地址。
            reason = "OCR request failed (%s)" % type(e).__name__
            rospy.logerr("Plate recognition API error: %s", reason)
            return {"error_code": "REQUEST_FAILED", "error_msg": reason}

    def draw_plate_info(self, input_frame, ocr_reply):
        """根据 OCR 回复绘制车牌边界，并用支持中文的字体标注号码。"""
        annotated_image = input_frame.copy()

        # 成功的 HTTP 状态不保证识别成功，仍需检查业务错误字段。
        if "error_code" in ocr_reply:
            reason = "API error_code=%s, error_msg=%s" % (
                ocr_reply["error_code"], ocr_reply.get("error_msg", "Unknown API error"))
            rospy.logerr("Plate recognition failed: %s (log_id=%s)",
                         reason, ocr_reply.get("log_id", "N/A"))
            return annotated_image, "RECOGNITION_FAILED: " + reason

        if not ocr_reply.get('words_result'):
            reason = "OCR response contains no words_result; no plate result available"
            rospy.logwarn("Plate recognition failed: %s (log_id=%s)",
                          reason, ocr_reply.get("log_id", "N/A"))
            return annotated_image, "RECOGNITION_FAILED: " + reason

        plate_details = ocr_reply['words_result']
        plate_number = plate_details.get('number', 'N/A')
        if not plate_number or plate_number == 'N/A':
            reason = "OCR words_result contains no plate number"
            rospy.logwarn("Plate recognition failed: %s", reason)
            return annotated_image, "RECOGNITION_FAILED: " + reason
        plate_vertices = plate_details.get('vertexes_location', None)

        if plate_vertices and len(plate_vertices) == 4:
            # 用四个顶点连接车牌外轮廓。
            vertex_points = np.array([[p['x'], p['y']] for p in plate_vertices], np.int32)
            cv2.polylines(annotated_image, [vertex_points], isClosed=True, color=(0, 255, 0), thickness=2)
            
            rospy.loginfo(f"Recognized plate: {plate_number}. Bounding box drawn.")
        else:
            rospy.logwarn("Plate number recognized but vertexes_location not found or invalid.")

        # 左上角显示车牌字符，黑色描边用于区分浅色背景。
        if self.annotation_font is not None:
            pil_image = PILImage.fromarray(cv2.cvtColor(annotated_image, cv2.COLOR_BGR2RGB))
            draw = ImageDraw.Draw(pil_image)
            draw.text((10, 10), plate_number, font=self.annotation_font, anchor="lt",
                      fill=(255, 255, 0), stroke_width=1, stroke_fill=(0, 0, 0))
            annotated_image = cv2.cvtColor(np.array(pil_image), cv2.COLOR_RGB2BGR)

        return annotated_image, plate_number

    def handle_recognition(self, request):
        """响应车牌识别请求，保存本次图像并返回识别字符串。"""
        if request.detect_flag==3:
            rospy.loginfo("I GOT Request:%d,Starting car plate detection",request.detect_flag)
            # 加锁获取本次识别使用的相机帧副本。
            with self.camera_frame_lock:
                recognition_frame = None if self.cached_camera_frame is None else self.cached_camera_frame.copy()
                
            # 尚未收到相机图像时直接返回错误结果。
            if recognition_frame is None:
                rospy.logwarn("No image available for recognition")
                return detectResponse("ERROR: No image available")
                
            # 提交图像并接收 OCR 的完整结构化回复。
            ocr_reply = self.recognize_plate(recognition_frame)
            
            if ocr_reply:
                # 将字符结果和边界信息写入本次结果图。
                annotated_frame, plate_number = self.draw_plate_info(recognition_frame, ocr_reply)
            else:
                rospy.logwarn("Plate recognition failed (API returned no valid result)")
                annotated_frame = recognition_frame.copy()
                plate_number = "RECOGNITION_FAILED"

            # 图片序号从节点启动后累加；再次启动时会覆盖同名文件。
            if not plate_number or plate_number == 'N/A':
                plate_number = "RECOGNITION_FAILED"
            if plate_number.startswith("RECOGNITION_FAILED"):
                cv2.putText(annotated_frame, plate_number, (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            try:
                os.makedirs(self.result_directory, exist_ok=True)
                with self.camera_frame_lock:
                    self.saved_result_count += 1
                    result_number = self.saved_result_count
                result_image_path = os.path.join(self.result_directory, "plate_%d.jpg" % result_number)
                if not cv2.imwrite(result_image_path, annotated_frame):
                    raise OSError("cv2.imwrite returned False")
                rospy.loginfo("Plate result saved to: %s", result_image_path)
            except (OSError, cv2.error) as exc:
                rospy.logerr("Failed to save plate result image: %s", exc)
            return detectResponse(plate_number)

if __name__ == '__main__':
    try:
        recognizer = PlateRecognizer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
