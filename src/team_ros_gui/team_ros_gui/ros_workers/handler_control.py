class ControlHandler:
    def __init__(self, ui):
        self.ui = ui

    def get_selected_mission(self):
        """ UR-005 사용자가 선택한 임무 정보 획득 """
        return self.ui.cb_mission.currentText()

    def get_selected_path(self):
        """ UR-010 다양한 순찰 경로 선택 정보 획득 """
        return self.ui.cb_path.currentText()

