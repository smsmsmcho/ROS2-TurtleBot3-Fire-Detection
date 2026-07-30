"""
test_cli.py
team_ros_bringup - 순찰 및 상태 제어 대화형 CLI 도구
"""

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from team_ros_interfaces.srv import StartPatrol, DebugEvent, SetInitialPose


class TestCLI(Node):

    def __init__(self):
        super().__init__('test_cli')
        self.start_patrol_client = self.create_client(StartPatrol, '/start_patrol')
        self.stop_patrol_client = self.create_client(Trigger, '/stop_patrol')
        self.resume_patrol_client = self.create_client(Trigger, '/resume_patrol')
        self.cancel_patrol_client = self.create_client(Trigger, '/cancel_patrol')
        self.debug_event_client = self.create_client(DebugEvent, '/debug/send_event')
        self.set_initial_pose_client = self.create_client(SetInitialPose, '/set_initial_pose')

    def send_initial_pose(self, x=-1.804, y=-0.293, yaw=-0.009):
        """AMCL 초기 위치 (/set_initial_pose) 퍼블리시 전송"""
        req = SetInitialPose.Request()
        req.x = float(x)
        req.y = float(y)
        req.yaw = float(yaw)
        req.frame_id = 'map'

        if not self.set_initial_pose_client.wait_for_service(timeout_sec=1.0):
            print('❌ /set_initial_pose 서비스를 찾을 수 없습니다.')
            return

        future = self.set_initial_pose_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(f'📍 [초기위치 설정 응답] success={res.success}, message="{res.message}" (x={x}, y={y}, yaw={yaw})')

    def send_start(self, route_id='Traj1'):
        req = StartPatrol.Request()
        req.route_id = route_id
        if not self.start_patrol_client.wait_for_service(timeout_sec=1.0):
            print('❌ /start_patrol 서비스를 찾을 수 없습니다.')
            return
        future = self.start_patrol_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(f'✅ [시작 응답] success={res.success}, message="{res.message}"')

    def send_stop(self):
        req = Trigger.Request()
        if not self.stop_patrol_client.wait_for_service(timeout_sec=1.0):
            print('❌ /stop_patrol 서비스를 찾을 수 없습니다.')
            return
        future = self.stop_patrol_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(f'⏹️ [중지/일시정지 응답] success={res.success}, message="{res.message}"')

    def send_resume(self):
        req = Trigger.Request()
        if not self.resume_patrol_client.wait_for_service(timeout_sec=1.0):
            print('❌ /resume_patrol 서비스를 찾을 수 없습니다.')
            return
        future = self.resume_patrol_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(f'▶️ [재개 응답] success={res.success}, message="{res.message}"')

    def send_cancel(self):
        req = Trigger.Request()
        if not self.cancel_patrol_client.wait_for_service(timeout_sec=1.0):
            print('❌ /cancel_patrol 서비스를 찾을 수 없습니다.')
            return
        future = self.cancel_patrol_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(f'🚫 [취소/초기화 응답] success={res.success}, message="{res.message}"')

    def send_debug_event(self, event_name='START_PATROL'):
        req = DebugEvent.Request()
        req.event_name = event_name
        if not self.debug_event_client.wait_for_service(timeout_sec=1.0):
            print(f'❌ /debug/send_event 서비스를 찾을 수 없습니다. ({event_name})')
            return
        future = self.debug_event_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(f'⚡ [FSM 이벤트 ({event_name}) 응답] success={res.success}, message="{res.message}"')


MENU_OPTIONS = [
    {"key": "0", "label": "AMCL 초기위치 설정 (x=-1.804, y=-0.293, yaw=-0.009)", "action": lambda cli: cli.send_initial_pose(-1.804, -0.293, -0.009)},
    {"key": "1", "label": "순찰 시작 (/start_patrol)", "action": lambda cli: cli.send_start()},
    {"key": "2", "label": "순찰 일시정지 (/stop_patrol)", "action": lambda cli: cli.send_stop()},
    {"key": "3", "label": "순찰 재개 (/resume_patrol)", "action": lambda cli: cli.send_resume()},
    {"key": "4", "label": "순찰 취소 (/cancel_patrol)", "action": lambda cli: cli.send_cancel()},
    {"key": "5", "label": "FSM BOOT_COMPLETED (부팅 완료)", "action": lambda cli: cli.send_debug_event('BOOT_COMPLETED')},
    {"key": "6", "label": "FSM START_PATROL (순찰 시작)", "action": lambda cli: cli.send_debug_event('START_PATROL')},
    {"key": "7", "label": "복귀 및 도킹 요청 (return_home)", "action": lambda cli: cli.send_debug_event('BATTERY_LOW')},
]


def print_menu():
    print('\n========================================')
    print(' 🤖 순찰 및 도킹 제어 대화형 테스트 CLI')
    print('========================================')
    for item in MENU_OPTIONS:
        print(f" [{item['key']}] {item['label']}")
    print(' [q] 종료')
    print('========================================')


def main(args=None):
    rclpy.init(args=args)
    cli = TestCLI()

    try:
        while rclpy.ok():
            print_menu()
            cmd = input('선택 > ').strip()
            if cmd.lower() in ['q', 'quit', 'exit']:
                break

            matched = False
            for item in MENU_OPTIONS:
                if cmd == item['key']:
                    item['action'](cli)
                    matched = True
                    break

            if not matched:
                print('⚠️ 잘못된 메뉴 선택입니다. 다시 입력해주세요.')
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        cli.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
