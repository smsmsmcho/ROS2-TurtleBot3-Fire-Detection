"""
test_cli.py
team_ros_bringup - 순찰 및 상태 제어 대화형 CLI 도구
"""

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from team_ros_interfaces.srv import StartPatrol, DebugEvent


class TestCLI(Node):

    def __init__(self):
        super().__init__('test_cli')
        self.start_patrol_client = self.create_client(StartPatrol, '/start_patrol')
        self.stop_patrol_client = self.create_client(Trigger, '/stop_patrol')
        self.resume_patrol_client = self.create_client(Trigger, '/resume_patrol')
        self.cancel_patrol_client = self.create_client(Trigger, '/cancel_patrol')
        self.debug_event_client = self.create_client(DebugEvent, '/debug/send_event')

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
            print('❌ /debug/send_event 서비스를 찾을 수 없습니다.')
            return
        future = self.debug_event_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res:
            print(f'⚡ [FSM 이벤트 ({event_name}) 응답] success={res.success}, message="{res.message}"')


def main(args=None):
    rclpy.init(args=args)
    cli = TestCLI()

    print('========================================')
    print(' 🤖 순찰 제어 대화형 테스트 CLI 키패드')
    print(' [1] 순찰 시작 (/start_patrol)')
    print(' [2] 순찰 일시정지 (/stop_patrol)')
    print(' [3] 순찰 재개 (/resume_patrol)')
    print(' [4] 순찰 완전 취소 (/cancel_patrol)')
    print(' [5] FSM BOOT_COMPLETED 이벤트 (부팅 완료)')
    print(' [6] FSM START_PATROL 이벤트 (순찰 시작)')
    print(' [q] 종료')
    print('========================================')

    try:
        while rclpy.ok():
            cmd = input('\n선택 (1:시작, 2:일시정지, 3:재개, 4:취소, 5:부팅완료, 6:FSM순찰시작, q:종료): ').strip()
            if cmd == '1':
                cli.send_start()
            elif cmd == '2':
                cli.send_stop()
            elif cmd == '3':
                cli.send_resume()
            elif cmd == '4':
                cli.send_cancel()
            elif cmd == '5':
                cli.send_debug_event('BOOT_COMPLETED')
            elif cmd == '6':
                cli.send_debug_event('START_PATROL')
            elif cmd.lower() in ['q', 'quit', 'exit']:
                break
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        cli.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
