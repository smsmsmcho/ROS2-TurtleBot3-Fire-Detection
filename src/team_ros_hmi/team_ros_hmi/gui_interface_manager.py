"""
gui_interface_manager.py
team_ros_hmi - GUI/HMI 연동 게이트웨이 노드
======================================================================
- 외부 인터페이스(GUI, 웹 등)를 위한 안정적인 API를 제공합니다.
- 외부의 단순한 명령을 내부 시스템의 FSM 이벤트로 변환하여 전달하는
  '게이트웨이' 역할을 수행하여, 핵심 로직과 UI를 분리합니다.
"""

import os
import yaml
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from team_ros_interfaces.srv import DispatchEvent, GetWaypoints, SetRemoteControl, SetInitialPose, StartPatrol
from team_ros_interfaces.msg import RobotStatus

try:
    from ament_index_python.packages import get_package_share_directory
    HAS_AMENT = True
except ImportError:
    HAS_AMENT = False


class GuiInterfaceManager(Node):
    """GUI/HMI 연동을 위한 게이트웨이 노드"""

    def __init__(self):
        super().__init__('gui_interface_manager')

        # 여러 서비스/클라이언트를 동시에 처리하기 위한 Reentrant 콜백 그룹
        self.cb_group = ReentrantCallbackGroup()

        self.current_robot_state = ""
        self.create_subscription(
            RobotStatus,
            '/robot_status',
            self._robot_status_callback,
            10
        )

        # 1. robot_state_manager와 통신할 이벤트 발송 클라이언트
        self.dispatch_event_client = self.create_client(
            DispatchEvent, '/dispatch_event', callback_group=self.cb_group
        )
        self.emergency_stop_client = self.create_client(
            Trigger, '/emergency_stop', callback_group=self.cb_group
        )

        # 2. patrol_manager와 통신할 클라이언트 (순찰 일시정지/재개)
        self.stop_patrol_client = self.create_client(
            Trigger, '/stop_patrol', callback_group=self.cb_group
        )
        self.resume_patrol_client = self.create_client(
            Trigger, '/resume_patrol', callback_group=self.cb_group
        )

        # 3. navigation_manager와 통신할 클라이언트 (AMCL 초기 위치 보정)
        self.set_initial_pose_client = self.create_client(
            SetInitialPose, '/set_initial_pose', callback_group=self.cb_group
        )

        self.network_disconnect_client = self.create_client(
            Trigger,
            "/network/disconnect",
            callback_group=self.cb_group
        )

        # GUI 노출 순찰 및 제어 서비스 API
        self._set_gui_api_service()

        self.get_logger().info("✅ GUI Interface Manager가 시작되었습니다. (/gui/* 서비스 및 토픽 제공 중)")

    def _set_gui_api_service(self):

        self.create_service(
            StartPatrol,
            "/gui/start_patrol",
            self._start_patrol_handler,
            callback_group=self.cb_group
        )
        self.create_service(Trigger, "/gui/cancel_patrol", lambda req, res: self._dispatch_event_handler(req, res, 'CANCEL_PATROL', "순찰 취소"), callback_group=self.cb_group)
        self.create_service(Trigger, "/gui/return_home", lambda req, res: self._dispatch_event_handler(req, res, 'ADMIN_RETURN_HOME', "강제 복귀"), callback_group=self.cb_group)
        self.create_service(Trigger, "/gui/stop_patrol", self._stop_patrol_handler, callback_group=self.cb_group)
        self.create_service(Trigger, "/gui/resume_patrol", self._resume_patrol_handler, callback_group=self.cb_group)

        # YAML 정보 요청 서비스 생성
        self.declare_parameter('yaml_path', '')
        self.create_service(
            GetWaypoints,
            '/gui/get_waypoints',
            self._get_waypoints_handler,
            callback_group=self.cb_group
        )

        # 원격 제어 (Remote Control) 인터페이스 설정
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(
            Twist,
            '/gui/cmd_vel',
            self._gui_cmd_vel_callback,
            10
        )

        self.create_service(
            SetRemoteControl,
            '/gui/set_remote_control',
            self._set_remote_control_handler,
            callback_group=self.cb_group
        )

        # AMCL 원클릭 초기위치 설정 서비스 API
        self.create_service(
            Trigger,
            '/gui/init_amcl_pose',
            self._init_amcl_pose_handler,
            callback_group=self.cb_group
        )

        # 긴급 정지 서비스 API
        self.create_service(Trigger, "/gui/emergency_stop", self._emergency_stop_handler, callback_group=self.cb_group)

        self.create_service(
            Trigger,
            "/gui/network_disconnect",
            self._network_disconnect_handler,
            callback_group=self.cb_group
        )

    def _robot_status_callback(self, msg: RobotStatus):
        self.current_robot_state = msg.state

    def _start_patrol_handler(self, request, response):
        """GUI 순찰 시작 핸들러 (StartPatrol.srv 사용: route_id 전달 및 FSM 이벤트 발송)"""
        route_id = request.route_id.strip() if request.route_id and request.route_id.strip() else "Traj1"
        self.get_logger().info(f"GUI 순찰 시작 요청 수신 -> route_id: '{route_id}'")

        param = Parameter(
            name='route_id',
            value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=route_id)
        )
        return self._dispatch_event_handler(
            request, response, 'START_PATROL', f"순찰 시작 (route_id: {route_id})", parameters=[param]
        )

    def _dispatch_event_handler(self, request, response, event_name, command_name, parameters=None):
        """FSM 이벤트를 발생시키는 공용 핸들러 (선택적 rcl_interfaces/Parameter[] 전달 지원)"""
        self.get_logger().info(f"GUI 명령 '{command_name}' 수신 -> FSM 이벤트 '{event_name}' 발송")

        if not self.dispatch_event_client.wait_for_service(timeout_sec=1.0):
            response.success = False
            response.message = "State Manager(/dispatch_event)에 연결할 수 없습니다."
            self.get_logger().error(response.message)
            return response

        # 사전 조건 확인 (예: START_PATROL 요청 시 로봇 상태 검증)
        if event_name == 'START_PATROL':
            if self.current_robot_state == 'PATROL':
                response.success = False
                response.message = "이미 순찰이 진행 중입니다."
                self.get_logger().warn(response.message)
                return response
            elif self.current_robot_state in ['STARTUP', 'EMERGENCY_STOP', 'ERROR', 'REMOTE_CONTROL', 'RETURN_HOME', 'ANOMALY_CHECK', 'WAIT_ADMIN']:
                response.success = False
                response.message = f"순찰을 시작할 수 없는 로봇 상태입니다 (현재 상태: {self.current_robot_state})."
                self.get_logger().warn(response.message)
                return response

        req = DispatchEvent.Request()
        req.event_name = event_name
        if parameters:
            req.parameters = parameters

        # 비동기로 서비스를 호출하고, GUI에는 즉시 응답을 보냅니다. (UX 향상)
        self.dispatch_event_client.call_async(req)

        response.success = True
        response.message = f"'{command_name}' 명령이 시스템에 전달되었습니다."
        return response

    def _stop_patrol_handler(self, request, response):
        """순찰 일시정지 (patrol_manager 직접 호출)"""
        self.get_logger().info("GUI 순찰 일시정지 명령 전달 -> /stop_patrol")
        if not self.stop_patrol_client.wait_for_service(timeout_sec=1.0):
            response.success = False
            response.message = "Patrol Manager(/stop_patrol)에 연결할 수 없습니다."
            self.get_logger().error(response.message)
            return response

        self.stop_patrol_client.call_async(Trigger.Request())
        response.success = True
        response.message = "순찰 일시정지 명령을 전달했습니다."
        return response

    def _resume_patrol_handler(self, request, response):
        """순찰 재개 (patrol_manager 직접 호출)"""
        self.get_logger().info("GUI 순찰 재개 명령 전달 -> /resume_patrol")
        if not self.resume_patrol_client.wait_for_service(timeout_sec=1.0):
            response.success = False
            response.message = "Patrol Manager(/resume_patrol)에 연결할 수 없습니다."
            self.get_logger().error(response.message)
            return response

        self.resume_patrol_client.call_async(Trigger.Request())
        response.success = True
        response.message = "순찰 재개 명령을 전달했습니다."
        return response

    def _resolve_yaml_path(self) -> str | None:
        """주행 경로 YAML 파일 경로 탐색 (Parameter -> Ament Package Share -> Fallback Path)"""
        param_path = self.get_parameter('yaml_path').value
        if param_path and os.path.exists(param_path):
            return param_path

        if HAS_AMENT:
            try:
                pkg_share = get_package_share_directory('team_ros_patrol')
                share_path = os.path.join(pkg_share, 'waypoints', 'ros_project_waypoints.yaml')
                if os.path.exists(share_path):
                    return share_path
            except Exception:
                pass

        # 소스 환경 경로 Fallback
        source_path = os.path.normpath(
            os.path.join(
                os.path.dirname(__file__), '..', '..', 'team_ros_patrol', 'waypoints', 'ros_project_waypoints.yaml'
            )
        )
        if os.path.exists(source_path):
            return source_path

        return None

    def _get_waypoints_handler(self, request, response):
        """주행경로(Waypoints) YAML 파일 정보를 GUI로 전달하는 서비스 핸들러"""
        self.get_logger().info("GUI로부터 주행경로(Waypoints) YAML 정보 요청 수신 -> /gui/get_waypoints")
        yaml_path = self._resolve_yaml_path()
        self.get_logger().info(f"🔍 YAML 경로 확인: {yaml_path}")

        if not yaml_path or not os.path.exists(yaml_path):
            response.success = False
            response.message = f"주행 경로 YAML 파일을 찾을 수 없습니다. (경로: {yaml_path})"
            response.yaml_raw = ""
            self.get_logger().error(response.message)
            return response

        try:
            with open(yaml_path, 'r', encoding='utf-8') as f:
                yaml_content = f.read()

            response.success = True
            response.yaml_raw = yaml_content
            self.get_logger().info(f"✅ GUI로 주행경로 YAML 데이터를 성공적으로 전달했습니다. ({yaml_path})")
        except Exception as e:
            response.success = False
            response.message = f"YAML 파일 읽기 오류: {str(e)}"
            response.yaml_raw = ""
            self.get_logger().error(response.message)

        return response

    def _gui_cmd_vel_callback(self, msg: Twist):
        """GUI 조종 신호 수신 게이트키퍼 (REMOTE_CONTROL 상태에서만 /cmd_vel로 중계)"""
        if self.current_robot_state == 'REMOTE_CONTROL':
            self.cmd_vel_pub.publish(msg)
        else:
            self.get_logger().warn(
                f"원격 제어 무시: 현재 로봇 상태가 REMOTE_CONTROL이 아닙니다. (현재: {self.current_robot_state})",
                throttle_duration_sec=2.0
            )

    def _set_remote_control_handler(self, request, response):
        """원격 제어 토글 요청 핸들러 (enable=True: ADMIN_REMOTE, enable=False: REMOTE_FINISHED)"""
        event_name = 'ADMIN_REMOTE' if request.enable else 'REMOTE_FINISHED'
        command_name = '원격 제어 활성화' if request.enable else '원격 제어 해제'
        return self._dispatch_event_handler(request, response, event_name, command_name)

    def _init_amcl_pose_handler(self, request, response):
        """원클릭 AMCL 초기 위치 설정 (YAML의 initial_pose 또는 기본 홈 위치 사용)"""
        self.get_logger().info("GUI 원클릭 AMCL 초기 위치 설정 요청 수신 -> /gui/init_amcl_pose")

        # [안전장치] /odom 등 센서 수신 및 부팅 완료(STANDBY) 후 초기 위치 설정을 허용합니다.
        if self.current_robot_state == 'STARTUP':
            response.success = False
            response.message = "초기 위치 설정 불가: 시스템 초기화 중입니다 (상태: STARTUP). 부팅 완료(STANDBY) 후 시도해 주세요."
            self.get_logger().warn(response.message)
            return response

        safe_states = ['STANDBY', 'IDLE', 'CHARGING', 'ERROR', '', 'UNKNOWN']
        if self.current_robot_state not in safe_states:
            response.success = False
            response.message = f"초기 위치 설정 불가: 로봇이 현재 활동 중입니다 (상태: {self.current_robot_state})."
            self.get_logger().warn(response.message)
            return response

        if not self.set_initial_pose_client.wait_for_service(timeout_sec=1.0):
            response.success = False
            response.message = "Navigation(/set_initial_pose) 서비스에 연결할 수 없습니다."
            self.get_logger().error(response.message)
            return response

        # 기본 초기 위치값 (-1.804, -0.293, -0.009)
        x, y, yaw, frame_id = -1.804, -0.293, -0.009, "map"

        # YAML 경로 탐색 후 initial_pose 읽기 시도
        yaml_path = self._resolve_yaml_path()
        if yaml_path and os.path.exists(yaml_path):
            try:
                with open(yaml_path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f)
                    if isinstance(data, dict):
                        frame_id = data.get('frame_id', 'map')
                        init_pose = data.get('initial_pose', {})
                        if init_pose:
                            x = float(init_pose.get('x', x))
                            y = float(init_pose.get('y', y))
                            yaw = float(init_pose.get('yaw', yaw))
            except Exception as e:
                self.get_logger().warn(f"YAML에서 initial_pose 읽기 실패, 기본값 사용: {e}")

        req = SetInitialPose.Request()
        req.x = x
        req.y = y
        req.yaw = yaw
        req.frame_id = frame_id

        self.set_initial_pose_client.call_async(req)
        response.success = True
        response.message = f"AMCL 초기 위치 설정 요청 완료 (x={x:.3f}, y={y:.3f}, yaw={yaw:.3f})"
        return response

    def _emergency_stop_handler(self, request, response):
        """GUI 긴급 정지 요청 -> robot_state_manager의 /emergency_stop 서비스 호출 중계"""
        self.get_logger().warn("🚨 GUI 긴급 정지 명령 수신 -> robot_state_manager (/emergency_stop) 호출 중계")
        if not self.emergency_stop_client.wait_for_service(timeout_sec=1.0):
            response.success = False
            response.message = "robot_state_manager (/emergency_stop) 서비스에 연결할 수 없습니다."
            self.get_logger().error(response.message)
            return response

        self.emergency_stop_client.call_async(Trigger.Request())
        response.success = True
        response.message = "비상 정지 명령이 robot_state_manager로 성공적으로 전달되었습니다."
        return response

    def _network_disconnect_handler(self, request, response):
        """
        GUI 네트워크 장애 테스트 요청을 NetworkController로 전달한다.

        GUI는 실제 Linux 네트워크 제어를 직접 수행하지 않는다.
        """

        self.get_logger().warn(
            "🚨 GUI 네트워크 장애 테스트 요청 수신"
        )

        if not self.network_disconnect_client.wait_for_service(
            timeout_sec=1.0
        ):
            response.success = False
            response.message = (
                "NetworkController(/network/disconnect)에 "
                "연결할 수 없습니다."
            )

            self.get_logger().error(response.message)
            return response

        future = self.network_disconnect_client.call_async(
            Trigger.Request()
        )

        # GUI Service는 비동기 처리
        future.add_done_callback(
            self._network_disconnect_response
        )

        response.success = True
        response.message = (
            "네트워크 장애 테스트 요청을 "
            "NetworkController에 전달했습니다."
        )

        return response


    def _network_disconnect_response(self, future):
        """NetworkController 응답 처리"""

        try:
            response = future.result()

            if response and response.success:
                self.get_logger().warn(
                    f"✅ NetworkController: {response.message}"
                )
            else:
                message = (
                    response.message
                    if response
                    else "응답 없음"
                )

                self.get_logger().error(
                    f"❌ NetworkController 네트워크 차단 실패: "
                    f"{message}"
                )

        except Exception as e:
            self.get_logger().error(
                f"❌ NetworkController 호출 예외: {e}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = GuiInterfaceManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
