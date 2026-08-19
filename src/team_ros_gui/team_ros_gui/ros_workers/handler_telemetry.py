class TelemetryHandler:
    def __init__(self, ui):
        self.ui = ui

    def update_battery(self, percentage):
        """ UR-001 배터리 상태 모니터링 (20% 이하 시 자동 충전 경고 표현) """
        self.ui.prog_battery.setValue(percentage)
        
        if percentage <= 35:
            # 20% 이하면 프로그래스바 색상을 붉은색으로 변경
            self.ui.prog_battery.setStyleSheet(
                "QProgressBar::chunk { background-color: #d9534f; }"
            )
        else:
            # 평상시 초록색
            self.ui.prog_battery.setStyleSheet(
                "QProgressBar::chunk { background-color: #5cb85c; }"
            )

    def update_sensor_health(self, status):
        """센서 연결 및 데이터 수신 상태 표시"""

        if status == "disconnected":
            self.ui.lbl_sensor_health.setText("연결 안됨")
            self.ui.lbl_sensor_health.setStyleSheet(
                "color: gray; font-weight: bold;"
            )

        elif status == "healthy":
            self.ui.lbl_sensor_health.setText("정상")
            self.ui.lbl_sensor_health.setStyleSheet(
                "color: green; font-weight: bold;"
            )

        elif status == "error":
            self.ui.lbl_sensor_health.setText("센서 이상 감지!")
            self.ui.lbl_sensor_health.setStyleSheet(
                "color: red; font-weight: bold;"
            )
