import os
from gtts import gTTS

# 오프라인에서 사용할 주요 안내 멘트 목록
AUDIO_MAP = {
    # 네트워크 유실 / 귀환
    "network_lost": "경고! 네트워크 연결이 유실되었습니다. 시작점으로 복귀합니다.",
    "return_start": "시작 지점으로 복귀합니다.",

    # 순찰 제어
    "patrol_cancel": "순찰이 취소되었습니다.",

}

# 저장 경로 지정
SAVE_DIR = os.path.expanduser("~/ros_main_project_01/src/team_ros_hmi/sounds")
os.makedirs(SAVE_DIR, exist_ok=True)

print("🔊 음성 파일 사전 생성 시작...")
for filename, text in AUDIO_MAP.items():
    filepath = os.path.join(SAVE_DIR, f"{filename}.mp3")
    try:
        tts = gTTS(text=text, lang="ko")
        tts.save(filepath)
        print(f"  ✅ [성공] {filename}.mp3 <- '{text}'")
    except Exception as e:
        print(f"  ❌ [실패] {filename}.mp3: {e}")

print("✨ 음성 파일 사전 생성 완료!")
