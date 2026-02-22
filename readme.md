# Doosan E0509 로봇암 시뮬레이션 컨트롤러

ROS2 Humble 기반 Doosan E0509 6축 산업용 로봇팔 시뮬레이션 컨트롤러.
PyQt5 GUI로 목표 좌표를 입력하고, MoveIt2로 모션 플래닝을 수행하여 로봇팔 말단(End-Effector)을 이동시킨다.

## 개발 환경

| 항목 | 버전 |
|------|------|
| OS | Ubuntu 22.04 (WSL2) |
| ROS2 | Humble Hawksbill |
| 언어 | Python 3.10 |
| GUI | PyQt5 |
| 모션 플래닝 | MoveIt2 + pymoveit2 |
| 시뮬레이션 | FakeSystem (mock_components) + RViz2 |
| 로봇 모델 | Doosan E0509 (doosan-robot2) |

## 프로젝트 구조

```
ros2_ws/
├── src/
│   └── my_ros2_assignment/
│       ├── package.xml                  # ROS2 패키지 메타데이터
│       ├── setup.py                     # 빌드 설정 (entry_points, data_files)
│       ├── setup.cfg                    # setuptools 설정
│       ├── resource/
│       │   └── my_ros2_assignment       # ament 인덱스 마커 파일
│       ├── launch/
│       │   └── sim.launch.py            # 시뮬레이션 환경 launch 파일
│       └── my_ros2_assignment/
│           ├── __init__.py
│           ├── my_node.py               # 엔트리포인트 (메인 실행 파일)
│           ├── robot_controller.py      # 로봇 제어 모듈 (MoveIt2 연동)
│           └── gui/
│               ├── __init__.py
│               └── main_window.py       # PyQt5 GUI 메인 창
├── readme.md
└── requirements.txt
```

## 실행 매뉴얼

### 1. 사전 준비 (최초 1회)

```bash
# ROS2 Humble 설치
sudo apt install ros-humble-desktop

# MoveIt2 설치
sudo apt install ros-humble-moveit ros-humble-moveit-configs-utils

# ros2_control 설치
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers

# 기타 도구 설치
sudo apt install ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui
sudo apt install ros-humble-xacro ros-humble-robot-state-publisher

# pip 패키지 설치
pip3 install -r requirements.txt

# 소스 패키지 클론
cd ~/ros2_ws/src
git clone https://github.com/AndrejOrsula/pymoveit2.git
git clone -b humble https://github.com/doosan-robotics/doosan-robot2.git
sudo apt install libpoco-dev
```

### 2. 빌드

```bash
cd ~/ros2_ws
colcon build --packages-skip dsr_realtime_control
source install/setup.bash
```

### 3. 실행

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
ros2 run my_ros2_assignment my_node
```

실행하면 다음이 자동으로 수행된다:
1. 시뮬레이션 환경 자동 실행 (`sim.launch.py` — MoveIt2 + RViz2 + FakeSystem)
2. ROS2 노드 초기화
3. 로봇 제어 노드(`RobotController`) 생성
4. PyQt5 GUI 창 표시

## 작동 로직

### 전체 흐름

```
사용자 입력 (GUI)
    ↓
좌표 파싱 + 검증
    ↓
RobotController.move_to_xyz()
    ↓
pymoveit2 → MoveIt2 move_group 액션 서버
    ↓
모션 플래닝 (경로 계획)
    ↓
FakeSystem 하드웨어에서 실행
    ↓
RViz2에서 시각화
```

### 모듈별 역할

#### `my_node.py` — 엔트리포인트
- 시뮬레이션 환경(MoveIt2 + RViz + FakeSystem)을 서브프로세스로 실행
- ROS2 초기화 및 `RobotController` 노드 생성
- `MultiThreadedExecutor`를 백그라운드 스레드에서 실행
- PyQt5 `QApplication` 시작 및 GUI 창 표시
- 종료 시 시뮬레이션 프로세스 정리

#### `robot_controller.py` — 로봇 제어 모듈
- `rclpy.Node`를 상속한 ROS2 노드
- `pymoveit2.MoveIt2`를 사용하여 MoveIt2 move_group 액션 서버와 통신
- `tf2_ros`로 엔드이펙터(link_6)의 실시간 좌표를 추적
- 주요 기능:
  - `move_to_xyz(x, y, z, relative)`: 절대/상대좌표 이동
  - `get_joint_positions()`: 6개 관절 각도 조회 (라디안)
  - `get_ee_position()`: 엔드이펙터 좌표 조회 (x, y, z)
  - `set_velocity_scaling(scaling)`: 속도 비율 설정 (0.01~1.0)
  - `set_acceleration_scaling(scaling)`: 가속도 비율 설정 (0.01~1.0)
- GUI 연동용 콜백 시스템 (이동 시작/완료/실패/로그)

#### `gui/main_window.py` — PyQt5 GUI
- QT Designer 없이 코드로 직접 구현
- `MoveThread(QThread)`로 로봇 이동을 별도 스레드에서 실행 (GUI 블로킹 방지)
- `pyqtSignal`로 스레드 간 안전한 UI 업데이트

#### `launch/sim.launch.py` — 시뮬레이션 환경
- `MoveItConfigsBuilder`로 Doosan E0509 MoveIt2 설정 로드
- `move_group` 액션 서버 실행
- RViz2 시각화
- `ros2_control` + FakeSystem (실제 로봇 없이 시뮬레이션)
- `robot_state_publisher` + static TF (world → base_link)

## 기능 설명

### 좌표 입력 및 이동
- **절대좌표**: base_link 기준 (x, y, z) 좌표로 이동
- **상대좌표**: 현재 위치에서 (dx, dy, dz)만큼 이동
- 좌표 범위: 각 축 -1.0 ~ 1.0m
- 작업 범위(1.0m) 초과 시 경고 표시

### 속도/가속도 제어
- 0.01 ~ 1.0 범위의 비율값으로 설정
- MoveIt2의 `max_velocity`, `max_acceleration` 파라미터에 반영

### 다중 목표점 순차 이동
- [목표점 추가] 버튼으로 좌표를 리스트에 추가
- [실행] 시 리스트의 좌표를 순서대로 이동
- 진행 상태 표시 (예: "이동 중 (2/4)")

### 실시간 상태 모니터링
- 0.5초 주기로 로봇 상태를 폴링하여 화면에 표시
- `/joint_states` 토픽에서 6개 관절 각도 (degree 변환)
- TF2에서 엔드이펙터(link_6) 절대 좌표

## UI 구성

```
┌──────────────────────────────────────────────┐
│  제어 패널                │  상태 패널        │
│                           │                   │
│  목표 좌표 (미터)         │  연결: 정상       │
│  X: [0.3]                 │  모션: 대기       │
│  Y: [0.0]                 │                   │
│  Z: [0.5]                 │  엔드이펙터 위치  │
│  ☐ 상대좌표 사용          │  x: 0.000  ...    │
│                           │                   │
│  속도/가속도 (0.01~1.0)   │  관절 각도 (deg)  │
│  속도:    [0.3]           │  J1: 0.0  ...     │
│  가속도:  [0.3]           │                   │
│                           │  로그:            │
│  [목표점 추가][선택 삭제] │  ┌──────────────┐ │
│  ┌─ 목표점 리스트 ──┐    │  │ 실시간 로그   │ │
│  │ (0.3, 0.0, 0.5)  │    │  │ ...           │ │
│  └───────────────────┘    │  └──────────────┘ │
│  [      실행       ]      │                   │
└──────────────────────────────────────────────┘
```

### 왼쪽: 제어 패널
| 요소 | 설명 |
|------|------|
| X, Y, Z 입력 | 목표 좌표 입력 (미터 단위) |
| 상대좌표 체크박스 | 체크 시 현재 위치 기준 상대 이동 |
| 속도 입력 | 로봇 이동 최대 속도 비율 |
| 가속도 입력 | 로봇 이동 최대 가속도 비율 |
| 목표점 추가 | 입력된 좌표를 목표점 리스트에 추가 |
| 선택 삭제 | 리스트에서 선택된 목표점 삭제 |
| 실행 | 이동 시작 (리스트가 있으면 순차 이동, 없으면 단일 이동) |

### 오른쪽: 상태 패널
| 요소 | 설명 |
|------|------|
| 연결 상태 | joint_states 수신 여부 (정상/대기 중) |
| 모션 상태 | 대기 / 이동 중 (n/m) |
| 엔드이펙터 위치 | 로봇 팔 끝의 현재 절대 좌표 (m) |
| 관절 각도 | 6개 관절의 현재 각도 (degree) |
| 로그 | 실시간 동작 로그 (스크롤 가능) |

## 프레임워크

### ROS2 (Robot Operating System 2)
로봇 소프트웨어 개발을 위한 미들웨어 프레임워크. 노드 간 토픽/서비스/액션 통신을 제공한다.

### MoveIt2
로봇 모션 플래닝 프레임워크. OMPL(Open Motion Planning Library)을 사용하여 충돌 없는 경로를 계산하고 실행한다.

### pymoveit2
MoveIt2의 Python 래퍼 라이브러리. `move_group` 액션 서버에 연결하여 Python에서 간단하게 모션 플래닝을 수행할 수 있다.

### PyQt5
Qt5의 Python 바인딩. GUI 구성, 이벤트 처리, 멀티스레딩(QThread)을 제공한다.

### ros2_control + FakeSystem
로봇 하드웨어 추상화 프레임워크. FakeSystem(mock_components)을 사용하여 실제 로봇 없이 시뮬레이션한다.

### TF2
ROS2의 좌표 변환 라이브러리. 로봇 각 링크의 실시간 위치를 추적하고 좌표 변환을 수행한다.
