# ros_main_project_01

ROS 2 수업 및 팀 프로젝트를 위한 워크스페이스입니다. 현재 저장소에는 로봇 시스템을 구성하기 위한 패키지 골격과 패키지 간 의존성만 구성되어 있으며, 실행 노드와 인터페이스는 아직 구현되지 않았습니다.

## 1. 프로젝트 소개

`team_ros_*` 패키지를 중심으로 상태 관리, 내비게이션, 인지, 데이터 관리, 안전 기능을 분리해 개발할 수 있도록 구성한 ROS 2 프로젝트입니다. `team_ros_bringup`은 향후 전체 시스템의 실행 구성을 담당할 예정입니다.

현재 구현 상태:

- 7개 ROS 2 패키지 디렉터리와 기본 빌드 설정이 존재합니다.
- Python 패키지는 현재 `__init__.py`만 포함하고 있어 실행 가능한 노드가 없습니다.
- 인터페이스 패키지는 `CMakeLists.txt`만 있으며 `.msg`, `.srv`, `.action` 정의가 없습니다.
- launch 파일, 지도 파일, 경유점 파일, 자동 실행 서비스는 확인되지 않습니다.

## 2. 서비스 시나리오

목표 시나리오는 다음과 같이 패키지별 책임을 나누는 것입니다.

1. `team_ros_bringup`이 전체 시스템을 시작합니다.
2. `team_ros_state_manager`가 로봇 상태를 관리합니다.
3. `team_ros_perception`이 센서 데이터를 처리합니다.
4. `team_ros_navigation`이 목표 위치와 이동을 처리합니다.
5. `team_ros_safety`가 센서와 이동 상태를 바탕으로 안전 동작을 담당합니다.
6. `team_ros_data_manager`가 센서 또는 상태 데이터를 관리합니다.

위 순서는 패키지 이름과 선언된 의존성을 바탕으로 한 설계 방향이며, 현재 동작하는 서비스 시나리오는 아직 구현되지 않았습니다.

## 3. 하드웨어 구성

저장소에는 특정 로봇, 센서, 컴퓨터 모델 또는 연결 방식이 기록되어 있지 않습니다.

| 구분           | 현재 확인 내용                       |
| -------------- | ------------------------------------ |
| 연산 장치      | 미정                                 |
| 구동 장치      | 미정                                 |
| 거리/환경 센서 | 미정 (`sensor_msgs` 의존성만 선언됨) |
| 카메라         | 미정 (`cv_bridge` 의존성만 선언됨)   |
| 네트워크/통신  | 미정                                 |

실제 장비를 연결할 때 모델명, 연결 포트, 프레임 이름, 센서 주기를 이 표에 추가해야 합니다.

## 4. 소프트웨어 구성

- ROS 2: 배포판은 저장소에 명시되지 않음
- 빌드 시스템: `ament_python`, `ament_cmake`, `colcon`
- 언어: Python 패키지 중심, 인터페이스 패키지는 CMake
- 주요 ROS 2 의존성: `rclpy`, `std_msgs`, `sensor_msgs`, `geometry_msgs`, `nav2_msgs`, `action_msgs`, `cv_bridge`
- 테스트 도구 의존성: `ament_copyright`, `ament_flake8`, `ament_pep257`, `python3-pytest`

## 5. 패키지 구조

```text
ros_main_project_01/                        # 워크스페이스 최상위 폴더
├── src/
│   ├── team_ros_bringup/               # Launch 파일, Config(YAML), Map 파일 통합 관리
│   ├── team_ros_interfaces/            # 사용자 정의 msg, srv, action 정의
│   ├── team_ros_state_manager/         # 전체 상태 머신(FSM), 미션 우선순위, LED/음성 제어
│   ├── team_ros_navigation/            # Nav2 연동, 경유점 주행 및 ArUco 정밀 도킹 제어
│   ├── team_ros_perception/            # 온습도/불꽃 센서 수신, ArUco 및 이상 징후 감지
│   ├── team_ros_data_manager/          # SQLite DB 기록, 사진 저장 및 보고서 생성
│   └── team_ros_safety/                # E-Stop, Heartbeat 통신 단절 감시 및 비상정지
```

각 Python 패키지는 `package.xml`, `setup.py`, `setup.cfg`, Python 모듈 디렉터리, 기본 lint 테스트 디렉터리를 포함합니다. 현재 `setup.py`의 `console_scripts`는 모두 비어 있습니다.

## 6. 설치 방법

ROS 2가 설치된 Linux 환경에서 실행합니다. ROS 2 배포판은 프로젝트에 고정되어 있지 않으므로 사용하는 배포판의 setup 파일을 먼저 source해야 합니다.

```bash
source /opt/ros/<ros2-distro>/setup.bash
cd /home/changmin/ros_main_project_01
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

`<ros2-distro>`는 실제 설치된 배포판 이름으로 바꿉니다. 예: `humble`, `jazzy`.

## 7. 빌드 방법

```bash
cd /home/changmin/ros_main_project_01
source /opt/ros/<ros2-distro>/setup.bash
colcon build --symlink-install
source install/setup.bash
```

특정 패키지만 빌드하려면 다음과 같이 실행합니다.

```bash
colcon build --packages-select team_ros_interfaces team_ros_bringup
```

## 8. 실행 방법

현재 모든 Python 패키지의 `console_scripts`가 비어 있고 launch 파일도 없으므로 실행할 노드 또는 통합 launch 명령은 정의되어 있지 않습니다. 따라서 현재 단계에서 확인 가능한 실행은 빌드 환경을 source하는 것까지입니다.

```bash
source install/setup.bash
ros2 pkg list | grep '^team_ros_'
```

노드와 launch 파일이 추가되면 이 절에 실제 `ros2 run` 또는 `ros2 launch` 명령을 기록해야 합니다.

## 9. 자동 실행 방법

현재 launch 파일, systemd unit, cron 설정, Docker/서비스 실행 설정이 없어 자동 실행은 구성되어 있지 않습니다. 자동 실행을 추가할 때는 `team_ros_bringup`에 launch 파일을 만들고, 운영 환경에 맞는 systemd unit 또는 로봇 시작 스크립트와 함께 이 절을 갱신해야 합니다.

## 10. 토픽, 서비스, 액션 목록

현재 소스에 노드와 사용자 정의 인터페이스 정의가 없어 실제 이름과 타입을 확인할 수 없습니다.

| 구분        | 목록                                                                   |
| ----------- | ---------------------------------------------------------------------- |
| 토픽        | 정의된 항목 없음                                                       |
| 서비스      | 정의된 항목 없음                                                       |
| 액션        | 정의된 항목 없음                                                       |
| 관련 의존성 | `std_msgs`, `sensor_msgs`, `geometry_msgs`, `nav2_msgs`, `action_msgs` |

실행 노드가 추가된 후 `ros2 topic list`, `ros2 service list`, `ros2 action list` 결과와 메시지 타입을 이 표에 반영해야 합니다.

## 11. 지도와 경유점 설명

지도(`.yaml`, `.pgm`, `.png` 등)와 경유점 좌표 파일이 저장소에 없습니다. 따라서 현재 사용할 지도, 좌표계, 시작 위치, 목표 위치, 경유점 순서는 정해지지 않았습니다.

내비게이션 구현 시 최소한 다음 정보를 추가해야 합니다.

- 지도 파일 및 `map_server` 설정 경로
- 지도 좌표계와 로봇 기준 프레임
- 초기 위치 추정 방법
- 경유점 이름, 순서, `x`, `y`, `yaw`
- 경유점 도달 판정과 실패 시 처리

## 12. 시험 결과

현재 저장소에서 확인되는 테스트는 각 Python 패키지의 기본 `ament` lint 테스트 템플릿입니다. 기능 노드, 통합 launch, 내비게이션, 센서, 안전 동작에 대한 시험 코드는 없습니다.

| 시험 항목             | 결과                      |
| --------------------- | ------------------------- |
| 패키지 구조 확인      | 7개 패키지 디렉터리 확인  |
| 기능 시험             | 미실시, 기능 노드 미구현  |
| 토픽/서비스/액션 시험 | 미실시, 인터페이스 미정의 |
| 실제 하드웨어 시험    | 미실시                    |

기능 구현 후 `colcon test` 결과, 시험 환경, 재현 명령과 통과/실패 내용을 이 절에 기록해야 합니다.

## 13. 알려진 문제

- 모든 패키지 설명과 라이선스가 아직 `TODO` 상태입니다.
- 실행 가능한 Python 노드와 `console_scripts`가 없습니다.
- `team_ros_interfaces`에 `.msg`, `.srv`, `.action` 파일 및 생성 설정이 없습니다.
- 통합 launch 파일과 자동 실행 설정이 없습니다.
- 하드웨어, 지도, 경유점, 토픽·서비스·액션 명세가 없습니다.
- ROS 2 배포판과 팀원별 담당 정보가 문서화되어 있지 않습니다.

## 14. 팀원 역할

현재 저장소에서 확인되는 관리자는 `changmin` 한 명이며, 팀원별 역할 정보는 없습니다.

| 이름      | 역할                                         |
| --------- | -------------------------------------------- |
| changmin  | 저장소 maintainer로 등록됨; 세부 담당은 미정 |
| 기타 팀원 | 미정                                         |

팀원 이름과 실제 담당 패키지 또는 기능을 확정한 뒤 이 표를 갱신해야 합니다.
