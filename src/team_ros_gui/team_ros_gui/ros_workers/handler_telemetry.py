class TelemetryHandler:
    def __init__(self, ui):
        self.ui = ui

    def update_battery(self, percentage):
        """ UR-001 배터리 상태 모니터링 (20% 이하 시 자동 충전 경고 표현) """
        self.ui.prog_battery.setValue(percentage)
        
        if percentage <= 20:
            # 20% 이하면 프로그래스바 색상을 붉은색으로 변경
            self.ui.prog_battery.setStyleSheet(
                "QProgressBar::chunk { background-color: #d9534f; }"
            )
        else:
            # 평상시 초록색
            self.ui.prog_battery.setStyleSheet(
                "QProgressBar::chunk { background-color: #5cb85c; }"
            )

    def update_sensor_health(self, is_healthy):
        """ UR-033 센서 이상 감지 상태 반영 """
        if is_healthy:
            self.ui.lbl_sensor_health.setText("정상")
            self.ui.lbl_sensor_health.setStyleSheet("color: green;")
        else:
            self.ui.lbl_sensor_health.setText("센서 이상 감지!")
            self.ui.lbl_sensor_health.setStyleSheet("color: red; font-weight: bold;")