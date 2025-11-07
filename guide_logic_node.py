#!/usr/bin/env python3
import rospy
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

class GuideLogicNode:
    def __init__(self):
        rospy.init_node('guide_logic_node')
        rospy.loginfo("🧠 Node Logic Dẫn đường đã khởi động.")

        # --- Trạng thái của robot ---
        # 'GUIDING': Đang di chuyển
        # 'PAUSED': Đã dừng 5s để chờ người
        self.state = 'GUIDING'
        self.final_goal = None # Lưu mục tiêu cuối cùng
        self.pause_timer = None # Biến giữ timer 5s

        # --- Kết nối tới move_base (Module 2) ---
        rospy.loginfo("Đang chờ action server 'move_base'...")
        self.move_base_client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.move_base_client.wait_for_server()
        rospy.loginfo("Đã kết nối tới 'move_base'.")

        # --- Subscribers ---
        # 1. Subcribe /voice_command (từ Module 1)
        rospy.Subscriber('/voice_command', String, self.voice_command_callback)
        
        # 2. Subcribe topic mục tiêu (để "nghe lén" và lưu lại)
        # (Nếu bạn dùng Rviz, nó thường là /move_base_simple/goal)
        rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.goal_callback)
        
        rospy.spin()

    def goal_callback(self, msg):
        """Hàm này được gọi khi có mục tiêu MỚI (từ Rviz/topic /move_base_simple/goal)"""
        rospy.loginfo("Đã nhận mục tiêu cuối cùng (Final Goal) mới và GỬI ĐI qua Action Client.")
        
        # 1. Chuyển đổi PoseStamped sang MoveBaseGoal
        move_goal = MoveBaseGoal()
        move_goal.target_pose.header = msg.header
        move_goal.target_pose.pose = msg.pose
        self.final_goal = move_goal # Lưu lại mục tiêu

        # --- BƯỚC QUAN TRỌNG: GỬI MỤC TIÊU QUA ACTION CLIENT ---
        if self.move_base_client.wait_for_server(rospy.Duration(1.0)):
            # Mục tiêu bây giờ được Action Client gửi, nên có thể hủy được
            self.move_base_client.send_goal(self.final_goal) 
        else:
            rospy.logerr("MoveBase Server không sẵn sàng để nhận Goal qua Action Client.")
            return

        # 2. Xử lý trạng thái (như logic cũ)
        if self.state == 'PAUSED':
            if self.pause_timer:
                self.pause_timer.shutdown()
                rospy.loginfo("Mục tiêu mới, hủy timer và tiếp tục đi.")
        
        self.state = 'GUIDING'

    def voice_command_callback(self, msg):
        """Hàm này được gọi khi Module 1 gửi lệnh âm thanh"""
        command = msg.data
        
        # Các lệnh này KHÔNG phải lệnh điều chỉnh
        is_corrective = command not in ["STAY_CENTER", "PERSON_LOST"]

        # --- Logic 1: Cần dừng robot ---
        if is_corrective and self.state == 'GUIDING':
            rospy.loginfo(f"Nhận lệnh điều chỉnh '{command}'. Dừng robot 5 giây.")
            self.state = 'PAUSED'
            
            # Hủy mục tiêu hiện tại của move_base (LÀM ROBOT DỪNG LẠI)
            self.move_base_client.cancel_all_goals()
            
            # Hủy timer cũ (nếu có) và tạo timer 5s mới
            if self.pause_timer:
                self.pause_timer.shutdown()
            self.pause_timer = rospy.Timer(
                rospy.Duration(5.0), 
                self.resume_guiding_callback, 
                oneshot=True
            )

        # --- Logic 2: Người dùng đã điều chỉnh XONG (trong lúc đang PAUSED) ---
        elif command == "STAY_CENTER" and self.state == 'PAUSED':
            rospy.loginfo("Người dùng đã điều chỉnh xong (STAY_CENTER).")
            # Nếu người dùng chỉnh xong sớm hơn 5s, hủy timer 5s
            if self.pause_timer:
                self.pause_timer.shutdown()
            
            # Tiếp tục di chuyển ngay lập tức
            self.resume_guiding_callback(None)

    def resume_guiding_callback(self, timer_event):
        """Hàm này được gọi sau 5s, hoặc khi người dùng đã OK"""
        
        # Chỉ resume nếu chúng ta đang ở trạng thái PAUSED
        if self.state == 'PAUSED':
            rospy.loginfo("Tiếp tục di chuyển tới mục tiêu.")
            self.state = 'GUIDING'
            self.pause_timer = None # Xóa timer
            
            # Gửi lại mục tiêu cuối cùng cho move_base
            if self.final_goal:
                self.move_base_client.send_goal(self.final_goal)

if __name__ == "__main__":
    try:
        GuideLogicNode()
    except rospy.ROSInterruptException:
        pass