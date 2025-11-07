#!/usr/bin/env python3
import rospy
import cv2
from cvzone.PoseModule import PoseDetector
from std_msgs.msg import String
import math
import message_filters
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped 
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
from cv_bridge import CvBridge, CvBridgeError # <<< SỬA ĐỔI: Import CvBridge

class PersonDetectorNode:
    def __init__(self):
        rospy.init_node('person_detector_node')
        rospy.loginfo("👁️ Node detect_people_ros 3D (Astra) starting...")

        self.bridge = CvBridge()
        self.detector = PoseDetector(trackCon=0.7) 

        # --- Publishers ---
        # Publisher cho vị trí 3D (Module 3 sẽ dùng)
        self.position_pub = rospy.Publisher('/guided_person/position', PointStamped, queue_size=10)
        # Publisher cho lệnh âm thanh (Module 4 sẽ dùng)
        self.command_pub = rospy.Publisher('/voice_command', String, queue_size=10)

        # --- Lấy thông số Camera (Bắt buộc cho 3D) ---
        rospy.loginfo("Đang chờ topic /camera/color/camera_info...")
        try:
            # Chờ 5 giây để lấy thông số 1 lần duy nhất khi khởi động
            cam_info_msg = rospy.wait_for_message('/camera/color/camera_info', CameraInfo, timeout=5.0)
            
            # Lưu các thông số nội tại (intrinsic parameters)
            self.K = cam_info_msg.K
            self.fx = self.K[0] # Tiêu cự x
            self.fy = self.K[4] # Tiêu cự y
            self.cx = self.K[2] # Tâm quang học x
            self.cy = self.K[5] # Tâm quang học y
            
            # Lưu frame_id của camera (ví dụ: 'camera_color_optical_frame')
            self.camera_frame_id = cam_info_msg.header.frame_id 
            rospy.loginfo(f"Đã nhận thông số Camera (fx={self.fx}, cx={self.cx}).")
        
        except rospy.ROSException as e:
            rospy.logerr(f"Không thể lấy CameraInfo từ /camera/color/camera_info: {e}.")
            rospy.logwarn("Chắc chắn rằng driver camera đang chạy!")
            rospy.signal_shutdown("Không có CameraInfo")
            return # Thoát khỏi __init__

        # --- Ngưỡng và Biến trạng thái ---
        self.margin = 15.0               # Ngưỡng pixel cho lệch khung hình
        # Sử dụng ngưỡng 300.0 từ code bạn cung cấp
        self.rotation_threshold = 200.0  
        self.dist_far = 1.5  # Ngưỡng quá xa (1.5 mét)
        self.bbox_height_near_threshold = 0.8
        self.dist_near = 1.0 # Ngưỡng quá gần (1.0 mét)
        
        self.current_state = "STAY_CENTER"

        # --- Đồng bộ hóa topic Ảnh Màu và Ảnh Sâu ---
        
        # QUAN TRỌNG: Đây phải là topic ảnh sâu đã "đăng ký" (registered)
        # để khớp với ảnh màu.
        color_topic = "/camera/color/image_raw"
        depth_topic = "/camera/depth/image_raw" 
        
        rospy.loginfo(f"Đang đồng bộ 2 topic: '{color_topic}' và '{depth_topic}'")
        
        color_sub = message_filters.Subscriber(color_topic, Image)
        depth_sub = message_filters.Subscriber(depth_topic, Image)

        # Đồng bộ 2 ảnh, cho phép chênh lệch tối đa 0.1 giây (slop=0.1)
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [color_sub, depth_sub], 
            queue_size=10, 
            slop=0.1
        )
        # Đăng ký hàm callback (sẽ được gọi khi có cả 2 ảnh)
        self.ts.registerCallback(self.sync_callback)
        
        rospy.loginfo("Node đã sẵn sàng. Đang chờ ảnh đồng bộ...")
    # <<< SỬA ĐỔI: Toàn bộ logic được chuyển vào hàm callback này
    # Thay thế toàn bộ hàm sync_callback cũ bằng hàm này
    # THAY THẾ TOÀN BỘ HÀM CŨ BẰNG HÀM NÀY
    # THAY THẾ TOÀN BỘ HÀM CŨ BẰNG HÀM NÀY
    # THAY THẾ TOÀN BỘ HÀM CŨ BẰNG HÀM NÀY
    def sync_callback(self, color_msg, depth_msg):
        
        # 1. Chuyển đổi ảnh
        try:
            color_image = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
            depth_image = self.bridge.imgmsg_to_cv2(depth_msg, "16UC1")
        except CvBridgeError as e:
            rospy.logerr(f"CvBridge Error: {e}")
            return

        # 2. Chạy bộ phát hiện
        img_processed = self.detector.findPose(color_image, draw=False)
        lmList, bboxInfo = self.detector.findPosition(img_processed, draw=False, bboxWithHands=False)

        new_state = "STAY_CENTER" 
        Z = 0.0 
        frame_height = color_image.shape[0] # Lấy chiều cao frame

        if bboxInfo: 
            current_bbox = bboxInfo["bbox"] 
            x, y, w, h = current_bbox # Lấy 'h' (chiều cao bbox)
            cv2.rectangle(img_processed, (x, y), (x + w, y + h), (0, 255, 0), 3)
            
            # 3. Lấy vị trí 3D (dùng median)
            center_u = x + w // 2
            center_v = y + h // 2
            box_size = 5
            try:
                depth_roi = depth_image[center_v - box_size : center_v + box_size, 
                                        center_u - box_size : center_u + box_size]
                non_zero_depths = depth_roi[depth_roi > 0]
                if non_zero_depths.size > 0:
                    depth = np.median(non_zero_depths)
                else:
                    depth = 0
            except IndexError:
                depth = 0 

            if depth > 0: 
                Z = float(depth) / 1000.0 # mm -> mét
                X = (center_u - self.cx) * Z / self.fx
                Y = (center_v - self.cy) * Z / self.fy
                
                # Publish (như cũ)
                point_msg = PointStamped()
                point_msg.header.stamp = color_msg.header.stamp
                point_msg.header.frame_id = self.camera_frame_id
                point_msg.point.x = X
                point_msg.point.y = Y
                point_msg.point.z = Z
                self.position_pub.publish(point_msg)
                
                cv2.putText(img_processed, f"Z: {Z:.2f}m", (x, y - 10), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            # --- LOGIC CẢNH BÁO ĐÃ SỬA LỖI ---
            
            # ƯU TIÊN 1: KIỂM TRA KHOẢNG CÁCH (Z)
            if Z > self.dist_far:
                new_state = "COME_FORWARD" 
            
            # ƯU TIÊN 2: KIỂM TRA QUÁ GẦN (DÙNG Z hoặc BBOX)
            elif (Z < self.dist_near and Z > 0):
                new_state = "STAY_BACK" # Cách 1: Dùng Z
            elif (Z == 0 and (h / frame_height) > self.bbox_height_near_threshold):
                new_state = "STAY_BACK" # Cách 2: Dùng BBox (dự phòng khi Z=0)
            
            # ƯU TIÊN 3: NẾU KHOẢNG CÁCH TỐT, MỚI KIỂM TRA LỆCH NGANG (X)
            elif new_state == "STAY_CENTER" and x < self.margin:
                new_state = "GO_LEFT"
            elif new_state == "STAY_CENTER" and (x + w > color_image.shape[1] - self.margin):
                new_state = "GO_RIGHT"
            
            # ƯU TIÊN 4: NẾU VỊ TRÍ TỐT, MỚI KIỂM TRA XOAY NGƯỜI
            elif new_state == "STAY_CENTER" and lmList:
                z_left_shoulder = lmList[11][2]
                z_right_shoulder = lmList[12][2]
                z_diff = z_left_shoulder - z_right_shoulder

                if z_diff < -self.rotation_threshold:
                    new_state = "TURN_LEFT"
                elif z_diff > self.rotation_threshold:
                    new_state = "TURN_RIGHT"
        
        else:
            new_state = "PERSON_LOST" 

        # 5. Gửi lệnh âm thanh (như cũ)
        if new_state != self.current_state:
            self.command_pub.publish(new_state)
            self.current_state = new_state
            if new_state != "STAY_CENTER":
                rospy.loginfo(f"Gửi lệnh: {new_state}")

        cv2.imshow("Detection 3D", img_processed)
        cv2.waitKey(1)
    def run(self):
        # <<< SỬA ĐỔI: Chỉ cần spin() để giữ node sống và nhận callback
        rospy.spin()
        # Dọn dẹp khi tắt node
        cv2.destroyAllWindows()

if __name__ == "__main__":
    try:
        node = PersonDetectorNode()
        node.run()
    except rospy.ROSInterruptException:
        pass