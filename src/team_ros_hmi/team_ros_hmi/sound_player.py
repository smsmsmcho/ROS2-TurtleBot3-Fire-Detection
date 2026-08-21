#!/usr/bin/env python3
"""
sound_player.py
team_ros_hmi - TTS Player Node
======================================================================
- /audio/command (team_ros_interfaces/msg/AudioCommand) 토픽을 수신하여
  gTTS(Google Text-to-Speech)로 텍스트 안내 음성을 재생합니다.
- /audio/set_mute 및 /audio/toggle_mute 서비스를 통한 사운드 뮤트(음소거) 기능 제공.
"""

import os
import queue
import shutil
import subprocess
import tempfile
import threading

import rclpy
from gtts import gTTS
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from team_ros_interfaces.msg import AudioCommand


class SoundPlayer(Node):
    """gTTS 기반 음성 안내(TTS) 전담 노드"""

    def __init__(self):
        super().__init__("sound_player")

        self.declare_parameter("topic_name", "/audio/command")
        self.declare_parameter("tts_language", "ko")
        self.declare_parameter("tts_slow", False)
        self.declare_parameter("enable_tts", True)

        self.topic_name = self.get_parameter("topic_name").value
        self.tts_language = self.get_parameter("tts_language").value
        self.tts_slow = bool(self.get_parameter("tts_slow").value)
        self.enable_tts = bool(self.get_parameter("enable_tts").value)

        self._current_process = None
        self._process_lock = threading.Lock()
        self._audio_queue = queue.Queue()

        # 뮤트 제어 서비스 생성
        self.create_service(SetBool, "/audio/set_mute", self._handle_set_mute)
        self.create_service(Trigger, "/audio/toggle_mute", self._handle_toggle_mute)

        self._worker_thread = threading.Thread(
            target=self._audio_worker,
            daemon=True
        )
        self._worker_thread.start()

        self.create_subscription(
            AudioCommand,
            self.topic_name,
            self._audio_command_callback,
            10
        )

        self.get_logger().info("sound_player (TTS 전담) 노드가 정상적으로 시작되었습니다.")
        self.get_logger().info(f"구독 토픽: {self.topic_name}, 음소거 여부: {not self.enable_tts}")

    def _handle_set_mute(self, request, response) -> SetBool.Response:
        mute = request.data
        self.enable_tts = not mute
        if mute:
            self._clear_queue()
            self.stop_audio()
        response.success = True
        response.message = f"사운드 뮤트 설정: {'음소거 ON (Muted)' if mute else '음소거 OFF (Unmuted)'}"
        self.get_logger().info(response.message)
        return response

    def _handle_toggle_mute(self, request, response) -> Trigger.Response:
        self.enable_tts = not self.enable_tts
        is_muted = not self.enable_tts
        if is_muted:
            self._clear_queue()
            self.stop_audio()
        response.success = True
        response.message = f"사운드 뮤트 토글: {'음소거 ON (Muted)' if is_muted else '음소거 OFF (Unmuted)'}"
        self.get_logger().info(response.message)
        return response

    def _audio_command_callback(self, msg: AudioCommand):
        if msg.type == AudioCommand.TYPE_STOP:
            self._clear_queue()
            self.stop_audio()
            return

        self._audio_queue.put(msg)

    def _clear_queue(self):
        try:
            while True:
                self._audio_queue.get_nowait()
        except queue.Empty:
            pass

    def _audio_worker(self):
        while rclpy.ok():
            try:
                msg = self._audio_queue.get(timeout=0.1)
            except queue.Empty:
                continue

            try:
                self._process_audio_command(msg)
            except Exception as e:
                self.get_logger().error(f"오디오 처리 중 오류 발생: {e}")

    def _process_audio_command(self, msg: AudioCommand):
        repeat = msg.repeat if msg.repeat > 0 else 1

        for _ in range(repeat):
            if msg.type == AudioCommand.TYPE_STOP:
                self.stop_audio()
                break

            # TTS 재생 (TYPE_TTS 및 TYPE_TTS_AND_EFFECT 포함)
            if msg.text:
                self._play_tts(msg.text)

    def _play_tts(self, text: str):
        if not self.enable_tts or not text:
            return

        if shutil.which("mpg123") is None:
            self.get_logger().error("mpg123 패키지가 시스템에 설치되어 있지 않습니다.")
            return

        self.get_logger().info(f"[TTS 안내음 재생] \"{text}\"")

        # 사전 정의 텍스트 매핑 (파일명)
        AUDIO_TEXT_MAP = {
            "경고! 네트워크 연결이 유실되었습니다. 시작점으로 복귀합니다.": "network_lost.mp3",
            "시작 지점으로 복귀합니다.": "return_start.mp3",
            "순찰이 취소되었습니다.": "patrol_cancel.mp3",
        }

        # 1. 사전 생성된 MP3 오디오 파일 탐색 (ROS 2 표준 install share 경로 탐색)
        if text in AUDIO_TEXT_MAP:
            target_filename = AUDIO_TEXT_MAP[text]
            local_mp3 = None
            try:
                from ament_index_python.packages import get_package_share_directory
                share_path = os.path.join(get_package_share_directory("team_ros_hmi"), "sounds", target_filename)
                if os.path.isfile(share_path):
                    local_mp3 = share_path
            except Exception:
                pass

            # Fallback: 소스/상대 경로 탐색
            if not local_mp3:
                src_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "sounds", target_filename))
                if os.path.isfile(src_path):
                    local_mp3 = src_path

            if local_mp3:
                self.get_logger().info(f"[오프라인 사전 생성 오디오 재생] \"{text}\" ({local_mp3})")
                self._play_mp3_file(local_mp3)
                return

        # 2. 온라인 gTTS 재생 및 임시 파일 사용
        mp3_path = None
        try:
            with tempfile.NamedTemporaryFile(
                delete=False,
                suffix=".mp3"
            ) as temp_mp3:
                mp3_path = temp_mp3.name

            tts = gTTS(
                text=text,
                lang=self.tts_language,
                slow=self.tts_slow
            )
            tts.save(mp3_path)
            self._play_mp3_file(mp3_path)

        except Exception as e:
            self.get_logger().error(f"gTTS 재생 오류 (네트워크 미연결 등): {e}")

        finally:
            if mp3_path and os.path.exists(mp3_path):
                try:
                    os.remove(mp3_path)
                except Exception as e:
                    self.get_logger().warn(f"임시 MP3 파일 삭제 실패: {e}")

    def _play_mp3_file(self, mp3_path: str):
        if shutil.which("mpg123") is None:
            self.get_logger().error("mpg123 패키지가 시스템에 설치되어 있지 않습니다.")
            return

        with self._process_lock:
            self._current_process = subprocess.Popen(
                ["mpg123", "-q", mp3_path],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL
            )

        try:
            self._current_process.wait()
        finally:
            with self._process_lock:
                self._current_process = None

    def stop_audio(self):
        with self._process_lock:
            if self._current_process is not None:
                try:
                    self._current_process.terminate()
                    self._current_process.wait(timeout=1.0)
                except Exception:
                    try:
                        self._current_process.kill()
                    except Exception:
                        pass
                self._current_process = None

        subprocess.run(
            ["pkill", "-f", "mpg123"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )


def main(args=None):
    rclpy.init(args=args)
    node = SoundPlayer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_audio()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
