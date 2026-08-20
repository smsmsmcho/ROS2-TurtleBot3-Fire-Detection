# ros_main_project_01

ROS 2 수업 및 팀 프로젝트를 위한 워크스페이스입니다. 유한 상태 머신(FSM)을 중심으로 주행, 센서 안전 감시, 비전 화재 감지, ArUco 마커 도킹, HMI 및 관제 GUI 노드가 통합 구동되도록 구성되어 있습니다.

## 1. 프로젝트 소개

`team_ros_*` 패키지를 중심으로 상태 관리, 내비게이션, 인지, 안전, 도킹, HMI, GUI 기능을 분리 개발한 ROS 2 프로젝트입니다. `team_ros_bringup`을 통해 전체 시스템을 일괄 기동할 수 있습니다.

현재 구현 상태:
- 10개 주요 ROS 2 패키지 노드 및 빌드 설정이 구현되어 있습니다.
- Python 노드 및 `team_ros_interfaces` (msg 3종, srv 9종) 인터페이스가 구현되어 있습니다.
- Launch 파일, 지도 파일 (`mod_project_map.yaml`), 경유점 파일 (`ros_project_waypoints.yaml`), ArUco 도킹 설정 파일, 오프라인시 사용하는 음성파일이 포함되어 있습니다.

## 2. 서비스 시나리오

1. 로봇에 전원이 들어오면 pm2, tmux를 통해 터틀봇 브링업 이후 프로젝트 브링업이 실행됩니다. 시스템이 정상 기동되어 `STANDBY` 상태가 되면 AMCL 초기 위치를 1회 설정합니다.
2. `team_ros_state_manager`가 로봇 전체 유한 상태 머신을 관리하고 서비스 및 이벤트를 처리합니다.
   - **전역 이벤트 (Global Event)**: 로봇의 현재 상태와 무관하게 즉시 상태가 전이됩니다. (예: 비상정지 요청 시 `EMERGENCY` 이벤트가 발생하면 어느 상태에서든 로봇이 shutdown 됨)
   - **로컬 이벤트 (Local Event)**: 특정 상태에 있을 때만 전이 규칙이 작동합니다. (예: `STANDBY` 대기 상태에서 `START_PATROL` 이벤트가 발생하면 `PATROL` 순찰 상태로 전이)
3. `team_ros_patrol`이 YAML 파일에 정의된 경유점 경로를 기반으로 순찰을 관리합니다.
4. `team_ros_navigation`이 Nav2와 연동하여 경유지로의 주행을 처리합니다.
5. `team_ros_perception`이 ONNX Runtime 기반 YOLOv8n 모델을 사용해 화재를 탐지하고 화재 정렬 제어를 수행합니다.
6. `team_ros_safety`가 아두이노 시리얼 통신으로 온습도·가스·불꽃 센서 데이터를 수집하고 네트워크 연결 감시를 수행합니다.
7. `team_ros_hmi`가 상황별 알림음(MP3) 재생 및 HMI 인터페이스 통지를 담당, gui와의 통신을 위한 인터페이스 노드를 포함합니다.
8. `team_ros_docking`이 비전 센서 기반 ArUco 마커(ID 16~18)를 인식하여 충전 스테이션 정밀 도킹을 수행합니다.
9. `team_ros_gui`가 PyQt5 기반 관제 화면을 통해 로봇 상태 모니터링, 센서 데이터 확인, 비디오 스트리밍, 수동 조종 및 네트워크 40초 차단 테스트 요청등 편리하게 사용할 수 있는 gui 기능을 제공합니다.

## 3. 하드웨어 구성

| 구분 | 확인 내용 |
| :--- | :--- |
| 연산 장치 | SBC (Raspberry Pi 4 / PC) |
| 구동 장치 | TurtleBot3 Burger (Dynamixel 모터, OpenCR) |
| 거리/환경 센서 | LDS LiDAR, Arduino 보드 (DHT 온습도 센서, Flame 불꽃 센서, 가스 센서) |
| 카메라 | USB Web Camera (`/camera/image_raw/compressed`) |
| 네트워크/통신 | Wi-Fi / LAN, Serial 통신 (`/dev/tb3_sensor`, 115200 Baud) |

## 4. 소프트웨어 구성

- ROS 2: Humble Hawksbill
- 빌드 시스템: `ament_python`, `ament_cmake`, `colcon`
- 언어 및 라이브러리: Python 3.10, C++ (Interfaces), PyQt5, OpenCV, ONNX Runtime, PyYAML
- 주요 ROS 2 의존성: `rclpy`, `std_msgs`, `sensor_msgs`, `geometry_msgs`, `nav2_msgs`, `action_msgs`, `cv_bridge`, `rcl_interfaces`
- 테스트 도구 의존성: `ament_copyright`, `ament_flake8`, `ament_pep257`, `python3-pytest`

## 5. 패키지 구조

```text
ros_main_project_01/
└── src/
    ├── team_ros_interfaces/       # 사용자 정의 msg, srv 인터페이스
    ├── team_ros_bringup/          # 전체 시스템 통합 Launch
    ├── team_ros_state_manager/    # 메인 유한 상태 머신(FSM) 상태 관리 노드
    ├── team_ros_navigation/       # Nav2 연동 및 Map Server 제어
    ├── team_ros_patrol/           # 경유점(Waypoint) 순찰 제어 노드
    ├── team_ros_perception/       # YOLOv8n 화재 검출 및 정렬 노드
    ├── team_ros_safety/           # 아두이노 센서 시리얼 연동 및 네트워크/환경 감시
    ├── team_ros_docking/          # ArUco 마커 기반 도킹 및 충전 제어
    ├── team_ros_hmi/              # MP3 음성/효과음 재생 및 HMI 관리
    └── team_ros_gui/              # PyQt5 기반 관제 GUI 노드
```

## 6. 설치 방법

ROS 2 Humble이 설치된 Linux 환경에서 실행합니다.

```bash
source /opt/ros/humble/setup.bash
cd ~/ros_main_project_01
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

## 7. 빌드 방법

```bash
cd ~/ros_main_project_01
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 8. 실행 방법

1. **전체 시스템 기동 (Bringup)**:
   ```bash
   source install/setup.bash
   ros2 launch team_ros_bringup bringup.launch.py
   ```

2. **관제 GUI 실행**:
   ```bash
   source install/setup.bash
   ros2 run team_ros_gui main_node
   ```

3. **개별 노드 및 패키지 실행**:
   - FSM 상태 관리자: `ros2 launch team_ros_state_manager state_manager.launch.py`
   - 내비게이션: `ros2 launch team_ros_navigation navigation.launch.py`
   - 순찰 관리: `ros2 launch team_ros_patrol patrol.launch.py`
   - 화재 감지: `ros2 launch team_ros_perception perception.launch.py`
   - 안전 센서: `ros2 launch team_ros_safety safety.launch.py`
   - 도킹 관리: `ros2 launch team_ros_docking docking.launch.py`
   - 출력 및 외부 인터페이스 관리: `ros2 launch team_ros_hmi hmi.launch.py`

4. **서비스 명령 예시**:
   - 순찰 시작 서비스 호출:
     ```bash
     ros2 service call /gui/start_patrol StartPatrol.srv "{route_id: 'Traj1'}"


## 9. 자동 실행 방법
현재 자동 실행이 이루어지고 있는 tmux 구성에 포함이 되어 있습니다. 터틀봇 전원을 키면 프로젝트 브링업 및 amcl localization 이 1회 자동으로 이루어집니다.

## 10. 주요 토픽, 서비스, 액션 목록

시스템 구동 및 모듈 간 연동에 사용되는 핵심 인터페이스 목록과 설명입니다.

### 1) 주요 토픽 (Topics)
- **`/robot_status`** (`team_ros_interfaces/msg/RobotStatus`)
  - 메인 FSM 상태(`state`), 세부 사유, 배터리 잔량 및 통합 에러 상태를 발행합니다.
- **`/patrol_status`** (`team_ros_interfaces/msg/PatrolStatus`)
  - 현재 순찰 진행 상태(`state`), 발생 이벤트, 현재 Target Waypoint ID 및 실시간 온습도 데이터를 발행합니다.
- **`/hmi/command`** (`team_ros_interfaces/msg/AudioCommand`)
  - HMI 스피커 노드로 음성(TTS) 및 효과음(경보, 순찰 시작, 충전 등) 재생 명령을 전달합니다.
- **`/camera/image_raw`** (`sensor_msgs/msg/CompressedImage`)
  - 웹캠으로부터 수집된 실시간 영상 스트림으로, YOLOv8 화재 탐지 및 관제 GUI 화면에 활용됩니다.
- **`/sensor/temperature`, `/sensor/humidity`, `/sensor/flame`** (`std_msgs/msg/Float32`, `Bool`)
  - 아두이노 보드 시리얼 통신으로 측정된 온습도 데이터 및 불꽃 감지 센서 상태를 발행합니다.
- **`/charging_dock/state`** (`std_msgs/msg/String`)
  - ArUco 마커 기반 충전 스테이션 도킹 진행 상태를 전달합니다.

### 2) 주요 서비스 (Services)
- **`/gui/start_patrol`** (`team_ros_interfaces/srv/StartPatrol`)
  - GUI 또는 사용자가 특정 순찰 경로(`route_id`)를 지정하여 순찰을 시작하도록 요청합니다.
- **`/dispatch_event`** (`team_ros_interfaces/srv/DispatchEvent`)
  - FSM 상태 전이를 발생시키기 위한 이벤트(비상정지, 순찰 취소, 복귀 등) 및 동적 파라미터를 발송합니다.
- **`/detect_fire`** (`team_ros_interfaces/srv/DetectFire`)
  - 비전 기반 YOLOv8 화재 탐지 서버 실행 및 탐지 처리를 요청합니다.
- **`/set_initial_pose`** (`team_ros_interfaces/srv/SetInitialPose`)
  - 내비게이션 AMCL 위치 추정을 위한 초기 위치 좌표(`x`, `y`, `yaw`)를 지정합니다.
- **`/start_docking` / `/cancel_docking`** (`std_srvs/srv/Trigger`)
  - ArUco 마커 기반 정밀 충전 도킹 알고리즘 시작 및 취소를 요청합니다.
- **`/gui/network_disconnect`** (`std_srvs/srv/Trigger`)
  - 관제 테스트용 네트워크 40초 차단 스크립트 실행을 요청합니다.

### 3) 주요 액션 (Actions)
- **`/navigate_to_pose`** (`nav2_msgs/action/NavigateToPose`)
  - Nav2 내비게이션 Stack을 호출하여 지정한 목표 위치로 로봇을 이동시킵니다.

### 4) 커스텀 인터페이스 (`team_ros_interfaces`)
- **메시지 (`msg`)**: `RobotStatus.msg`, `PatrolStatus.msg`, `AudioCommand.msg` (3종)
- **서비스 (`srv`)**: `StartPatrol.srv`, `DispatchEvent.srv`, `DetectFire.srv`, `GetWaypoints.srv`, `NavigateToWaypoint.srv`, `SetInitialPose.srv`, `SetRemoteControl.srv`, `WaypointTask.srv`, `DebugPatrol.srv` (9종)

## 11. 지도와 경유점 설명

- 지도 파일: `src/team_ros_navigation/config/mod_project_map.yaml` (`mod_project_map.pgm`)
- 초기 위치: `x: -1.804`, `y: -0.293`, `yaw: -0.009` (`frame_id: map`)
- 경유점 설정: `src/team_ros_patrol/waypoints/ros_project_waypoints.yaml`
  - `wp1` ~ `wp10` 좌표 및 태스크 지정 (`wp8`: 화재 탐지 및 정렬 구역 `FIRE_SEARCH_AND_ALIGN`)
- 순찰 경로 (Trajectories):
  - `Traj1`: `wp3` → `wp5` → `wp7` → `wp9`
  - `Traj2`: `wp2` → `wp4` → `wp6` → `wp8` → `wp10`
- 도킹 스테이션 설정: `src/team_ros_docking/config/docking_config.yaml` (Station 16, 17, 18)

## 12. 시험 결과

| 시험 항목 | 결과 내용 |
| :--- | :--- |
| 패키지 빌드 확인 | 패키지 `colcon build` 정상 완료 |
| 노드 및 FSM 전이 시험 | `DispatchEvent` 및 GUI 연동을 통한 11개 FSM 상태 전이 동작 확인 |
| 순찰 및 주행 시험 | `patrol_manager` 및 Nav2 연동 기반 Traj1, Traj2 경유지 주행 확인 |
| 화재 탐지 시험 | YOLOv8n ONNX 모델을 사용해 비전으로 불을 감지, 불꽃 센서로 감지 `DetectFire` 서비스 연동 테스트 완료 |
| ArUco 도킹 시험 | ArUco 마커 ID 16 인식 및 도킹 위치 접근 제어 동작 확인 |
| 관제 GUI 및 네트워크 시험 | PyQt5 GUI 연동, 상태 표시, 순찰 경로 선택, 순찰 시작 텔레메트리 표시 및 40초 네트워크 차단 테스트 확인 |

## 13. 알려진 문제

- 센서 시리얼 포트(`/dev/tb3_sensor`) 미연결 시 안전 노드 실행 중 예외 처리에 주의해야 합니다.

## 14. 팀원 역할

| 이름 | 역할 |
| :--- | :--- |
| 박창민 | 시스템 통합 및 자율주행/내비게이션/비전 담당 — SLAM 매핑, Nav2 파라미터 튜닝, 비전 알고리즘, 개별 노드들이 충돌 없이 하나의 시스템으로 돌아가게 묶는 역할 수행. | 
| 조성민 | 센서/하드웨어 담당 — 라이다 센서 데이터 연동, 온습도 및 불꽃 센서의 전기적 신호 처리 수행. |
| 박준영 | GUI/원격제어 담당 — PyQt 기반의 실시간 관제 대시보드(화면) 디자인 및 구성, 데드맨 스위치 UX 구현. |
