# Doosan E0509 로봇암 시뮬레이션 컨트롤러

ROS2 Humble 기반 Doosan E0509 6축 산업용 로봇팔 시뮬레이션 컨트롤러.
PyQt5 GUI로 목표 좌표를 입력하고, MoveIt2로 모션 플래닝을 수행하여 로봇팔 말단(End-Effector)을 이동시킨다.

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
sudo apt install libpoco-dev

# pip 패키지 설치
pip3 install -r requirements.txt
```

### 2. 빌드 및 실행

```bash
cd ros2_ws
colcon build --packages-skip dsr_realtime_control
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

- **`my_node.py`** — 엔트리포인트. 시뮬레이션 환경을 서브프로세스로 실행하고, ROS2 초기화 후 GUI를 시작한다.
- **`robot_controller.py`** — 로봇 제어 모듈. pymoveit2를 사용하여 MoveIt2와 통신하고, tf2_ros로 엔드이펙터 좌표를 추적한다.
- **`gui/main_window.py`** — PyQt5 GUI. QThread로 로봇 이동을 별도 스레드에서 실행하여 GUI 블로킹을 방지한다.
- **`launch/sim.launch.py`** — MoveIt2 + RViz2 + FakeSystem 시뮬레이션 환경을 구성하는 launch 파일.

## 기능 설명

### 좌표 입력 및 이동
- **절대좌표**: base_link 기준 (x, y, z) 좌표로 이동
- **상대좌표**: 현재 위치에서 (dx, dy, dz)만큼 이동
- 좌표 범위: 각 축 -1.0 ~ 1.0m

### 속도/가속도 제어
- 0.01 ~ 1.0 범위의 비율값으로 설정
- MoveIt2의 max_velocity, max_acceleration 파라미터에 반영

### 다중 목표점 순차 이동
- [목표점 추가] 버튼으로 좌표를 리스트에 추가
- [실행] 시 리스트의 좌표를 순서대로 이동
- 진행 상태 표시 (예: "이동 중 (2/4)")

### 실시간 상태 모니터링
- 0.5초 주기로 로봇 상태를 폴링하여 화면에 표시
- 6개 관절 각도 (degree) 및 엔드이펙터 절대 좌표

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
| 속도 / 가속도 입력 | 로봇 이동 최대 속도·가속도 비율 |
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

| 프레임워크 | 설명 |
|-----------|------|
| **ROS2 Humble** | 로봇 소프트웨어 미들웨어. 노드 간 토픽/서비스/액션 통신 제공 |
| **MoveIt2** | 모션 플래닝 프레임워크. OMPL로 충돌 없는 경로를 계산·실행 |
| **pymoveit2** | MoveIt2의 Python 래퍼. move_group 액션 서버에 연결하여 모션 플래닝 수행 |
| **PyQt5** | Qt5 Python 바인딩. GUI 구성, 이벤트 처리, 멀티스레딩(QThread) 제공 |
| **ros2_control + FakeSystem** | 하드웨어 추상화 프레임워크. FakeSystem으로 실제 로봇 없이 시뮬레이션 |
| **TF2** | 좌표 변환 라이브러리. 로봇 각 링크의 실시간 위치 추적 |
