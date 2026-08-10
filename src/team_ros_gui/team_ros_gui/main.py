import sys
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QGridLayout, QFormLayout, QGroupBox, 
                             QLabel, QPushButton, QComboBox, QProgressBar, QTextEdit)
from PyQt5.QtCore import Qt

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("야간 무인 환경 측정 및 화재 감시 관제 시스템")
        self.resize(1200, 800) # 창 초기 크기 설정

        # 메인 도화지 (Central Widget) 설정
        self.centralwidget = QWidget()
        self.setCentralWidget(self.centralwidget)

        # 전체 레이아웃 (가로로 2분할: 좌측 Visual / 우측 나머지)
        self.main_layout = QHBoxLayout(self.centralwidget)

        # UI 생성 함수들 호출
        self.init_visual_group()
        self.init_right_panel()

    def init_visual_group(self):
        """ 1. Visual 그룹박스 (화면 왼쪽 - 카메라 전용) """
        self.gb_visual = QGroupBox("Fire Detection Camera")
        visual_layout = QVBoxLayout(self.gb_visual)

        # 실시간 카메라 라벨 (맵 지우고 카메라가 꽉 차게!)
        self.lbl_camera = QLabel("실시간 화재 감시 스트리밍")
        self.lbl_camera.setStyleSheet("background-color: #1e1e1e; color: white; font-size: 20px; font-weight: bold;")
        self.lbl_camera.setAlignment(Qt.AlignCenter)

        self.lbl_camera.setMinimumSize(640, 480)

        visual_layout.addWidget(self.lbl_camera)

        # 메인 레이아웃의 왼쪽에 추가 (가로 비율 6 차지)
        self.main_layout.addWidget(self.gb_visual, stretch=6)


    def init_right_panel(self):
        """ 우측 패널 (Status, Telemetry, Control, Logging) """
        right_panel_layout = QVBoxLayout()

        # ----------------------------------------------------
        # 2. Mission & Status 그룹박스
        # ----------------------------------------------------
        self.gb_status = QGroupBox("Mission & Status")
        status_layout = QGridLayout(self.gb_status) # 바둑판 정렬

        self.cb_mission = QComboBox()
        self.cb_mission.addItems(["대기", "환경 측정 및 화재 감시"])
        status_layout.addWidget(QLabel("임무 선택 :"), 0, 0)
        status_layout.addWidget(self.cb_mission, 0, 1)

        self.cb_path = QComboBox()
        self.cb_path.addItems(["경로 A", "경로 B"])
        status_layout.addWidget(QLabel("순찰 경로 :"), 1, 0)
        status_layout.addWidget(self.cb_path, 1, 1)

        self.prog_patrol = QProgressBar()
        self.prog_patrol.setValue(0)
        status_layout.addWidget(QLabel("순찰 진행률 :"), 2, 0)
        status_layout.addWidget(self.prog_patrol, 2, 1)

        self.lbl_led_status = QLabel()
        self.lbl_led_status.setFixedSize(30, 30)
        self.lbl_led_status.setStyleSheet("background-color: gray; border-radius: 15px;")
        status_layout.addWidget(QLabel("상태 (LED) :"), 3, 0)
        status_layout.addWidget(self.lbl_led_status, 3, 1)

        self.lbl_temp_value = QLabel("0.0 °C")
        status_layout.addWidget(QLabel("현재 온도 :"), 4, 0)
        status_layout.addWidget(self.lbl_temp_value, 4, 1)

        self.lbl_humid_value = QLabel("0.0 %")
        status_layout.addWidget(QLabel("현재 습도 :"), 5, 0)
        status_layout.addWidget(self.lbl_humid_value, 5, 1)

        right_panel_layout.addWidget(self.gb_status)

        # ----------------------------------------------------
        # 3. Telemetry & Health 그룹박스
        # ----------------------------------------------------
        self.gb_telemetry = QGroupBox("Telemetry & Health")
        telemetry_layout = QFormLayout(self.gb_telemetry) # 폼(라벨-위젯 쌍) 정렬

        self.prog_battery = QProgressBar()
        self.prog_battery.setValue(0)
        telemetry_layout.addRow("배터리 잔량 :", self.prog_battery)

        self.lbl_heartbeat = QLabel("통신 대기 중...")
        telemetry_layout.addRow("통신 상태 :", self.lbl_heartbeat)

        self.lbl_sensor_health = QLabel("센서 확인 중...")
        telemetry_layout.addRow("센서 상태 :", self.lbl_sensor_health)

        right_panel_layout.addWidget(self.gb_telemetry)

        # ----------------------------------------------------
        # 4. Control 그룹박스
        # ----------------------------------------------------
        self.gb_control = QGroupBox("Control")
        control_layout = QGridLayout(self.gb_control)

        self.btn_set_initial = QPushButton("Initial Pose 설정")
        self.btn_start_mission = QPushButton("순찰 임무 시작")
        control_layout.addWidget(self.btn_set_initial, 0, 0)
        control_layout.addWidget(self.btn_start_mission, 0, 1)

        self.btn_estop = QPushButton("비상 정지 (E-STOP)")
        self.btn_estop.setStyleSheet("background-color: #d9534f; color: white; font-weight: bold; height: 35px;")
        
        self.btn_estop_release = QPushButton("비상 정지 해제")
        self.btn_estop_release.setStyleSheet("height: 35px;")
        
        control_layout.addWidget(self.btn_estop, 1, 0)
        control_layout.addWidget(self.btn_estop_release, 1, 1)

        right_panel_layout.addWidget(self.gb_control)

        # ----------------------------------------------------
        # 5. Logging 그룹박스
        # ----------------------------------------------------
        self.gb_logging = QGroupBox("System Logging")
        logging_layout = QVBoxLayout(self.gb_logging)

        self.lbl_save_status = QLabel("데이터 기록 : 대기 중...")
        logging_layout.addWidget(self.lbl_save_status)

        self.txt_event_log = QTextEdit()
        self.txt_event_log.setReadOnly(True)
        self.txt_event_log.append("[시스템] 관제 GUI 시스템이 시작되었습니다.")
        logging_layout.addWidget(self.txt_event_log)

        right_panel_layout.addWidget(self.gb_logging)

        # 우측 패널을 메인 레이아웃에 추가 (가로 비율 4 차지)
        self.main_layout.addLayout(right_panel_layout, stretch=4)

    def closeEvent(self, event):
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())