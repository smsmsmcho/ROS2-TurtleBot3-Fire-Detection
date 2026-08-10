class ControlHandler:
    def __init__(self, ui):
        self.ui = ui
        self.init_ui_logic()

    def init_ui_logic(self):
        """ 내부 UI 버튼 클릭 시의 UI 잠금 처리 (ROS 발행은 main_node.py에서 처리됨) """
        # 초기에 해제 버튼은 비활성화
        self.ui.btn_estop_release.setEnabled(False)
        
        self.ui.btn_estop.clicked.connect(self.lock_ui_on_estop)
        self.ui.btn_estop_release.clicked.connect(self.unlock_ui)

    def get_selected_mission(self):
        """ UR-005 사용자가 선택한 임무 정보 획득 """
        return self.ui.cb_mission.currentText()

    def get_selected_path(self):
        """ UR-010 다양한 순찰 경로 선택 정보 획득 """
        return self.ui.cb_path.currentText()

    def lock_ui_on_estop(self):
        """ UR-041 비상정지 시 관리자가 해제하기 전까지 다른 명령 거부 (UI 잠금) """
        self.ui.btn_start_mission.setEnabled(False)
        self.ui.btn_set_initial.setEnabled(False)
        self.ui.cb_mission.setEnabled(False)
        self.ui.cb_path.setEnabled(False)
        
        self.ui.btn_estop.setEnabled(False)
        self.ui.btn_estop_release.setEnabled(True)

    def unlock_ui(self):
        """ UR-042 안전 확인 후 비상정지 해제 및 UI 잠금 해제 """
        self.ui.btn_start_mission.setEnabled(True)
        self.ui.btn_set_initial.setEnabled(True)
        self.ui.cb_mission.setEnabled(True)
        self.ui.cb_path.setEnabled(True)
        
        self.ui.btn_estop.setEnabled(True)
        self.ui.btn_estop_release.setEnabled(False)