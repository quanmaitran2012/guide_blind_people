#!/usr/bin/env python3
import rospy
from std_msgs.msg import String # Sửa: Dùng String
from gtts import gTTS
from playsound import playsound
import os

class SoundFeedbackVN:
    def __init__(self):
        rospy.init_node('sound_feedback_vn')
        
        # Ánh xạ Lệnh (String) sang Văn bản Tiếng Việt (dict)
        self.command_map = {
            # --- Lệnh cũ ---
            "GO_LEFT": "Đi sang trái",
            "GO_RIGHT": "Đi sang phải",
            "TURN_LEFT": "Quay sang trái",
            "TURN_RIGHT": "Quay sang phải",
            
            # --- THÊM LỆNH MỚI TẠI ĐÂY ---
            "COME_FORWARD": "Tiến lên một chút",
            "STAY_BACK": "Lùi lại một chút",
            "PERSON_LOST": "Đang tìm bạn, bạn ở đâu?",
            "STAY_CENTER": "Đang ở vị trí tốt" # Thêm câu này để xác nhận
        }
        
        self.last_command = "STAY_CENTER"
        self.cooldown = rospy.get_param('~cooldown', 3.0) 
        self.last_time = rospy.Time.now()

        rospy.Subscriber('/voice_command', String, self.callback)
        rospy.loginfo("🔊 Node sound_feedback_vn đã sẵn sàng (với lệnh khoảng cách).")
        rospy.spin()
    def speak(self, text):
        """Phát âm thanh tiếng Việt bằng Google TTS"""
        try:
            tts = gTTS(text=text, lang='vi')
            filename = "/tmp/voice_vn.mp3"
            tts.save(filename)
            playsound(filename)
            os.remove(filename)
        except Exception as e:
            rospy.logerr(f"Lỗi khi phát âm thanh: {e}")

    def callback(self, msg):
        command = msg.data # Lấy chuỗi string từ message
        now = rospy.Time.now()
        delta_t = (now - self.last_time).to_sec()

        if delta_t < self.cooldown:  # tránh nói quá nhiều lần
            return

        # Nếu là lệnh ở giữa, reset trạng thái
        if command == "STAY_CENTER":
            self.last_command = "STAY_CENTER"
            return
        
        # Chỉ nói nếu lệnh khác với lệnh cuối cùng
        if command != self.last_command:
            text_to_speak = self.command_map.get(command)
            
            if text_to_speak:
                rospy.loginfo(f"Nhận lệnh '{command}', nói: '{text_to_speak}'")
                self.speak(text_to_speak)
                self.last_command = command
                self.last_time = now

if __name__ == "__main__":
    try:
        SoundFeedbackVN()
    except rospy.ROSInterruptException:
        pass