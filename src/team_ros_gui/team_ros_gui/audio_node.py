import rclpy
from rclpy.node import Node
from robot_audio_interfaces.msg import AudioCommand
import pyttsx3
import threading

class AudioNode(Node):
    def __init__(self):
        super().__init__('robot_audio_node')

        
        
        self.sub = self.create_subscription(
            AudioCommand, 
            '/tts_cmd', 
            self.tts_callback, 
            10
        )
        
        # 속도 설정 등 불필요한 부분 제거, 가장 기본 상태로 초기화
        self.engine = pyttsx3.init()
        self.get_logger().info("오디오 노드 준비 완료")

    def tts_callback(self, msg):
        # TYPE_TTS 든 TYPE_TTS_AND_EFFECT 든 모두 반응하도록 수정
        if msg.type in [AudioCommand.TYPE_TTS, AudioCommand.TYPE_TTS_AND_EFFECT]:
            self.get_logger().info(f"[음성 출력] {msg.text}")
            
            # 멈춤(GUI 렉) 방지를 위한 스레드 처리만 유지
            threading.Thread(target=self.speak, args=(msg.text, msg.volume, msg.repeat), daemon=True).start()

    def speak(self, text, volume, repeat):
        try:
            safe_volume = max(0.0, min(float(volume), 1.0))
            self.engine.setProperty('volume', safe_volume)
            
            for _ in range(int(repeat)):
                self.engine.say(text)
                self.engine.runAndWait()
        except Exception as e:
            self.get_logger().error(f"TTS 에러: {e}")

def main(args=None):
    rclpy.init(args=args)
    audio_node = AudioNode()
    
    try:
        rclpy.spin(audio_node)
    except KeyboardInterrupt:
        pass
    finally:
        audio_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()