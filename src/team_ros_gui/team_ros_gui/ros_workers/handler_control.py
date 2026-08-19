class ControlHandler:
    def __init__(self, ui, ros_node): 
        self.ui = ui
        self.ros_node = ros_node
        self.loaded_routes = {}
        
        self.setup_ui_defaults()
        self.connect_signals()

    def setup_ui_defaults(self):
        self.ui.cb_mission.clear()
        self.ui.cb_mission.addItem("환경 측정 및 화재 감시")

    def connect_signals(self):
        self.ui.btn_set_initial.clicked.connect(self.ros_node.handle_set_initial_pose)
        self.ui.btn_start_mission.clicked.connect(self.ros_node.handle_start_mission)
        self.ui.btn_estop.clicked.connect(self.ros_node.handle_estop)
        self.ui.btn_network_disconnect.clicked.connect(self.ros_node.handle_network_disconnect)
        self.ui.sig_remote_mode.connect(self.ros_node.request_remote_control)
        self.ui.sig_cmd_vel.connect(self.ros_node.publish_cmd_vel)
        self.ui.btn_remote_mode.toggled.connect(self.ros_node.handle_remote_mode_toggle)

    def setup_routes_from_yaml(self, yaml_data):
        if not yaml_data or 'trajectories' not in yaml_data:
            print("[경고] YAML 데이터가 비어있거나 'trajectories' 항목이 없습니다.")
            return

        self.loaded_routes = yaml_data['trajectories']
        
        self.ui.cb_path.clear()
        for traj in self.loaded_routes:
            traj_name = traj.get('name')
            if traj_name:
                self.ui.cb_path.addItem(traj_name)
                
        print(f"[시스템] 콤보박스에 경로 {self.ui.cb_path.count()}개를 성공적으로 세팅했습니다!")