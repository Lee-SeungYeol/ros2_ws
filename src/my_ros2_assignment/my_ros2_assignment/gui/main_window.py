"""
main_window.py — 메인 GUI 창

[ 이 파일이 하는 일 ]
PyQt5로 만든 GUI 창. 두 부분으로 구성:
- 왼쪽: 제어 패널 (좌표 입력, 옵션, 실행 버튼)
- 오른쪽: 상태 패널 (연결 상태, 모션 상태, 관절 각도, 로그)
QT Designer 없이 코드로 직접 구현.

[ PyQt5 핵심 개념 ]
- QWidget: 화면에 보이는 모든 것의 기본 클래스 (버튼, 텍스트, 창 등)
- Layout: 위젯들을 자동으로 정렬해주는 도구
  - QVBoxLayout: 위에서 아래로 세로 정렬 (V = Vertical)
  - QHBoxLayout: 왼쪽에서 오른쪽으로 가로 정렬 (H = Horizontal)
- Signal/Slot: PyQt5의 이벤트 시스템
  - Signal: "이벤트 발생!" 알림 (예: 버튼 클릭됨)
  - Slot: 이벤트가 발생하면 실행할 함수
  - 연결: button.clicked.connect(함수)  ← 버튼 클릭 시 '함수' 실행
- QThread: 별도 스레드에서 작업 실행 (GUI가 멈추지 않게)

[ 스레드 안전성 ]
PyQt5 규칙: UI 변경은 반드시 '메인 스레드'에서만 해야 함.
ROS2 콜백은 '백그라운드 스레드'에서 호출됨.
→ 해결: pyqtSignal로 메인 스레드에 전달 후 UI 변경.
  백그라운드 스레드 → signal.emit() → 메인 스레드에서 slot 함수 실행 → UI 변경

[ GUI 레이아웃 ]
┌──────────────────────────────────────────────┐
│  제어 패널                │  상태 패널        │
│                           │                   │
│  목표 좌표 (미터)         │  연결: 정상       │
│  X: [0.3]                 │  모션: 대기       │
│  Y: [0.0]                 │                   │
│  Z: [0.5]                 │  엔드이펙터 위치  │
│  ☐ 상대좌표 사용          │  x: 0.000  ...    │
│                           │                   │
│  속도/가속도 (0.0~1.0)    │  관절 각도 (deg)  │
│  속도:    [0.3]           │  J1: 0.0  ...     │
│  가속도:  [0.3]           │                   │
│                           │  로그:            │
│  [목표점 추가][선택 삭제] │  ┌──────────────┐ │
│  ┌─ 목표점 리스트 ──┐    │  │ 실시간 로그   │ │
│  │ (0.3, 0.0, 0.5)  │    │  │ ...           │ │
│  └───────────────────┘    │  └──────────────┘ │
│  [      실행       ]      │                   │
└──────────────────────────────────────────────┘
"""

from PyQt5.QtWidgets import (
    QMainWindow,    # 메인 창 (메뉴바, 상태바 포함 가능)
    QWidget,        # 모든 위젯의 기본 클래스
    QHBoxLayout,    # 가로 레이아웃
    QVBoxLayout,    # 세로 레이아웃
    QGroupBox,      # 테두리+제목이 있는 그룹 박스
    QLabel,         # 텍스트 표시 라벨
    QLineEdit,      # 한 줄 텍스트 입력 필드
    QCheckBox,      # 체크박스
    QPushButton,    # 버튼
    QTextEdit,      # 여러 줄 텍스트 (로그 출력용)
    QListWidget,    # 리스트 위젯 (목표점 목록 표시용)
)
from PyQt5.QtCore import QThread, QTimer, pyqtSignal
import math


# ============================================================
#  Doosan E0509 입력값 범위 상수
# ============================================================

# 좌표 입력 범위 (미터) — E0509 작업 반경 약 0.9m
COORD_MIN = -1.0
COORD_MAX = 1.0

# 속도/가속도 입력 범위 (비율)
SCALING_MIN = 0.01
SCALING_MAX = 1.0


class MoveThread(QThread):
    """
    로봇 이동을 별도 스레드에서 실행하는 클래스.

    [ 왜 스레드가 필요한가? ]
    robot.move_to_xyz()는 로봇이 목표에 도달할 때까지 '블로킹'됨 (몇 초 걸림).
    메인 스레드에서 실행하면 그 동안 GUI가 멈춤 (버튼 안 눌림, 화면 안 바뀜).
    → QThread에서 실행하면 GUI는 정상 동작 + 로봇은 백그라운드에서 이동.

    [ 시그널 (Signal) ]
    스레드 → 메인 스레드로 결과를 알려주는 방법.
    - finished: 모든 목표점 이동 완료 시 발생
    - error: 이동 중 에러 발생 시 발생 (에러 메시지 전달)
    - progress: 현재 몇 번째 목표점인지 알려줌 (예: 2/5)
    """
    finished = pyqtSignal()          # 전체 이동 완료 시그널
    error = pyqtSignal(str)          # 에러 시그널 (에러 메시지)
    progress = pyqtSignal(int, int)  # 진행 상태 (현재 번호, 전체 개수)

    def __init__(self, robot, waypoints, relative):
        super().__init__()
        self._robot = robot
        self._waypoints = waypoints  # [(x,y,z), (x,y,z), ...] 목표점 리스트
        self._relative = relative    # True=상대좌표, False=절대좌표

    def run(self):
        """
        스레드에서 실행되는 함수.
        목표점 리스트를 순서대로 이동.

        예: waypoints = [(0.3,0,0.5), (0.2,0.1,0.4)]
        → 첫번째 좌표로 이동 → 완료 → 두번째 좌표로 이동 → 완료
        """
        total = len(self._waypoints)
        for i, (x, y, z) in enumerate(self._waypoints):
            self.progress.emit(i + 1, total)
            try:
                self._robot.move_to_xyz(x, y, z, self._relative)
            except Exception as e:
                self.error.emit(str(e))
                return
        self.finished.emit()


class MainWindow(QMainWindow):
    """
    메인 GUI 창.

    [ 클래스 변수: pyqtSignal ]
    다른 스레드(ROS2 콜백)에서 GUI를 안전하게 업데이트하기 위한 시그널.
    ROS2 콜백 → signal.emit() → 메인 스레드에서 slot 함수 실행 → UI 변경
    """

    # 시그널 정의 (클래스 변수로 선언해야 함 — PyQt5 규칙)
    _sig_log = pyqtSignal(str)              # 로그 메시지 시그널
    _sig_motion_started = pyqtSignal()      # 이동 시작 시그널
    _sig_motion_completed = pyqtSignal()    # 이동 완료 시그널
    _sig_motion_failed = pyqtSignal(str)    # 이동 실패 시그널

    def __init__(self, robot):
        """
        매개변수:
            robot: RobotController 인스턴스 (로봇 제어 객체)
        """
        super().__init__()
        self._robot = robot
        self._move_thread = None    # 현재 실행 중인 이동 스레드
        self._waypoints = []        # 목표점 리스트 [(x,y,z), ...]

        self.setWindowTitle('Doosan E0509 Controller')
        self.setGeometry(100, 100, 750, 550)  # 창 위치(x,y) + 크기(가로,세로)

        # 중앙 위젯 + 좌우 레이아웃
        central = QWidget()
        self.setCentralWidget(central)
        layout = QHBoxLayout(central)

        # 왼쪽: 제어 패널 / 오른쪽: 상태 패널
        layout.addWidget(self._create_control_panel())
        layout.addWidget(self._create_status_panel())

        # ── 시그널 → 슬롯 연결 ──
        # signal.connect(slot): "이 시그널이 발생하면 이 함수를 실행해라"
        self._sig_log.connect(self._append_log)
        self._sig_motion_started.connect(self._on_motion_started)
        self._sig_motion_completed.connect(self._on_motion_completed)
        self._sig_motion_failed.connect(self._on_motion_failed)

        # ── 로봇 콜백 → 시그널 emit ──
        # lambda: 이름 없는 짧은 함수. lambda msg: ... 는 def f(msg): ... 과 같음
        # 로봇 콜백(백그라운드 스레드) → signal.emit() → 메인 스레드에서 UI 변경
        self._robot.set_on_log(lambda msg: self._sig_log.emit(msg))
        self._robot.set_on_motion_started(lambda: self._sig_motion_started.emit())
        self._robot.set_on_motion_completed(lambda: self._sig_motion_completed.emit())
        self._robot.set_on_motion_failed(lambda msg: self._sig_motion_failed.emit(msg))

        # ── 상태 업데이트 타이머 ──
        # QTimer: 일정 시간마다 함수를 자동 호출
        # 500ms(0.5초)마다 관절 각도, 엔드이펙터 위치를 읽어서 화면에 표시
        self._timer = QTimer()
        self._timer.timeout.connect(self._update_status)
        self._timer.start(500)

    # ============================================================
    #  제어 패널 생성
    # ============================================================

    def _create_control_panel(self):
        """왼쪽 제어 패널을 생성하여 반환."""
        group = QGroupBox('제어 패널')
        layout = QVBoxLayout()

        # 좌표 입력 (x, y, z)
        layout.addWidget(QLabel('목표 좌표 (미터)'))
        self._input_x = self._add_input_row(layout, 'X:', '0.3')
        self._input_y = self._add_input_row(layout, 'Y:', '0.0')
        self._input_z = self._add_input_row(layout, 'Z:', '0.5')

        # 절대/상대 좌표 체크박스
        self._check_relative = QCheckBox('상대좌표 사용')
        layout.addWidget(self._check_relative)

        # 속도 / 가속도
        layout.addWidget(QLabel(''))
        layout.addWidget(QLabel('속도 / 가속도 (0.01 ~ 1.0)'))
        self._input_vel = self._add_input_row(layout, '속도:', '0.3')
        self._input_acc = self._add_input_row(layout, '가속도:', '0.3')

        # 목표점 추가/삭제 버튼
        layout.addWidget(QLabel(''))
        btn_row = QHBoxLayout()
        btn_add = QPushButton('목표점 추가')
        btn_add.clicked.connect(self._on_add_waypoint)
        btn_remove = QPushButton('선택 삭제')
        btn_remove.clicked.connect(self._on_remove_waypoint)
        btn_row.addWidget(btn_add)
        btn_row.addWidget(btn_remove)
        layout.addLayout(btn_row)

        # 목표점 리스트
        self._waypoint_list = QListWidget()
        self._waypoint_list.setMaximumHeight(100)
        layout.addWidget(self._waypoint_list)

        # 실행 버튼
        self._btn_execute = QPushButton('실행')
        self._btn_execute.setMinimumHeight(40)
        self._btn_execute.clicked.connect(self._on_execute)
        layout.addWidget(self._btn_execute)

        group.setLayout(layout)
        return group

    # ============================================================
    #  상태 패널 생성
    # ============================================================

    def _create_status_panel(self):
        """오른쪽 상태 패널을 생성하여 반환."""
        group = QGroupBox('상태 패널')
        layout = QVBoxLayout()

        # 연결 상태
        self._label_connection = QLabel('연결: 확인 중...')
        layout.addWidget(self._label_connection)

        # 모션 상태 (대기 / 이동 중)
        self._label_motion = QLabel('모션: 대기')
        layout.addWidget(self._label_motion)

        # 엔드이펙터(로봇 팔 끝) 좌표
        layout.addWidget(QLabel(''))
        layout.addWidget(QLabel('엔드이펙터 위치 (m):'))
        self._label_ee = QLabel('x: -  y: -  z: -')
        layout.addWidget(self._label_ee)

        # 관절 각도 (6개)
        layout.addWidget(QLabel(''))
        layout.addWidget(QLabel('관절 각도 (deg):'))
        self._label_joints = QLabel('J1: -  J2: -  J3: -\nJ4: -  J5: -  J6: -')
        layout.addWidget(self._label_joints)

        # 실시간 로그 (스크롤 가능한 텍스트 영역)
        layout.addWidget(QLabel(''))
        layout.addWidget(QLabel('로그:'))
        self._log_area = QTextEdit()
        self._log_area.setReadOnly(True)
        layout.addWidget(self._log_area)

        group.setLayout(layout)
        return group

    # ============================================================
    #  목표점 관리
    # ============================================================

    def _on_add_waypoint(self):
        """
        [목표점 추가] 버튼 클릭 시 호출.
        현재 X, Y, Z 입력값을 목표점 리스트에 추가한다.

        사용법:
        1. X, Y, Z에 좌표 입력
        2. [목표점 추가] 클릭 → 리스트에 추가됨
        3. 다른 좌표 입력 → [목표점 추가] 클릭 → 또 추가
        4. [실행] 클릭 → 리스트의 좌표를 순서대로 이동
        """
        coords = self._parse_coordinates()
        if coords is None:
            return
        x, y, z = coords
        self._waypoints.append((x, y, z))
        self._waypoint_list.addItem(f'({x:.3f}, {y:.3f}, {z:.3f})')
        self._append_log(f'목표점 추가: ({x:.3f}, {y:.3f}, {z:.3f})')

    def _on_remove_waypoint(self):
        """[선택 삭제] 버튼 클릭 시 호출. 리스트에서 선택된 목표점을 삭제."""
        row = self._waypoint_list.currentRow()
        if row >= 0:
            removed = self._waypoints.pop(row)
            self._waypoint_list.takeItem(row)
            self._append_log(f'목표점 삭제: ({removed[0]:.3f}, {removed[1]:.3f}, {removed[2]:.3f})')
        else:
            self._append_log('삭제할 목표점을 선택해주세요.')

    # ============================================================
    #  실행
    # ============================================================

    def _on_execute(self):
        """
        [실행] 버튼 클릭 시 호출.
        - 목표점 리스트가 있으면 → 순서대로 이동
        - 리스트가 비었으면 → 입력창의 좌표로 단일 이동
        """
        # 속도/가속도 파싱 + 검증
        vel = self._parse_float(self._input_vel.text(), '속도')
        acc = self._parse_float(self._input_acc.text(), '가속도')
        if vel is None or acc is None:
            return

        # 범위 검증 (0.01 ~ 1.0)
        if not (SCALING_MIN <= vel <= SCALING_MAX):
            self._append_log(f'속도는 {SCALING_MIN}~{SCALING_MAX} 범위여야 합니다. (입력: {vel})')
            return
        if not (SCALING_MIN <= acc <= SCALING_MAX):
            self._append_log(f'가속도는 {SCALING_MIN}~{SCALING_MAX} 범위여야 합니다. (입력: {acc})')
            return

        self._robot.set_velocity_scaling(vel)
        self._robot.set_acceleration_scaling(acc)
        relative = self._check_relative.isChecked()

        # 목표점 결정
        if self._waypoints:
            points = list(self._waypoints)
            self._append_log(f'{len(points)}개 목표점 순차 이동 시작')
        else:
            coords = self._parse_coordinates()
            if coords is None:
                return
            points = [coords]

        # 별도 스레드에서 이동 실행
        self._btn_execute.setEnabled(False)
        self._move_thread = MoveThread(self._robot, points, relative)
        self._move_thread.progress.connect(self._on_progress)
        self._move_thread.finished.connect(self._on_move_done)
        self._move_thread.error.connect(self._on_motion_failed)
        self._move_thread.start()

    def _on_progress(self, current, total):
        """순차 이동 진행 상태 표시. 예: '모션: 이동 중 (2/5)'"""
        self._label_motion.setText(f'모션: 이동 중 ({current}/{total})')

    def _on_move_done(self):
        """모든 목표점 이동 완료 시 호출."""
        self._label_motion.setText('모션: 대기')
        self._btn_execute.setEnabled(True)

    # ============================================================
    #  콜백 (로봇 → GUI)
    # ============================================================

    def _on_motion_started(self):
        """로봇 이동 시작 시 호출 (시그널 경유)."""
        self._label_motion.setText('모션: 이동 중...')
        self._btn_execute.setEnabled(False)

    def _on_motion_completed(self):
        """로봇 이동 완료 시 호출 (시그널 경유). _on_move_done에서 처리하므로 패스."""
        pass

    def _on_motion_failed(self, msg=''):
        """로봇 이동 실패 시 호출 (시그널 경유)."""
        self._label_motion.setText('모션: 대기')
        self._btn_execute.setEnabled(True)

    # ============================================================
    #  상태 업데이트 (타이머)
    # ============================================================

    def _update_status(self):
        """
        QTimer에 의해 0.5초마다 자동 호출.
        로봇의 현재 관절 각도와 엔드이펙터 위치를 읽어서 화면에 표시.
        """
        # 관절 각도 업데이트
        joints = self._robot.get_joint_positions()
        if joints and len(joints) >= 6:
            self._label_connection.setText('연결: 정상')
            # 라디안 → 도(degree) 변환: 180도 = π 라디안
            degs = [math.degrees(j) for j in joints]
            self._label_joints.setText(
                f'J1: {degs[0]:6.1f}   J2: {degs[1]:6.1f}   J3: {degs[2]:6.1f}\n'
                f'J4: {degs[3]:6.1f}   J5: {degs[4]:6.1f}   J6: {degs[5]:6.1f}'
            )
        else:
            self._label_connection.setText('연결: 대기 중...')

        # 엔드이펙터 위치 업데이트
        ee = self._robot.get_ee_position()
        if ee:
            self._label_ee.setText(
                f'x: {ee["x"]:.4f}   y: {ee["y"]:.4f}   z: {ee["z"]:.4f}'
            )

    # ============================================================
    #  입력값 파싱 + 검증
    # ============================================================

    def _parse_coordinates(self):
        """
        X, Y, Z 입력 필드에서 좌표를 읽어 검증 후 반환.
        실패 시 로그에 에러 메시지를 출력하고 None 반환.

        반환값: (x, y, z) 튜플 또는 None
        """
        x = self._parse_float(self._input_x.text(), 'X')
        y = self._parse_float(self._input_y.text(), 'Y')
        z = self._parse_float(self._input_z.text(), 'Z')
        if x is None or y is None or z is None:
            return None

        # 좌표 범위 검증
        for name, val in [('X', x), ('Y', y), ('Z', z)]:
            if not (COORD_MIN <= val <= COORD_MAX):
                self._append_log(
                    f'{name} 좌표는 {COORD_MIN}~{COORD_MAX}m 범위여야 합니다. (입력: {val})'
                )
                return None
        return (x, y, z)

    def _parse_float(self, text, field_name):
        """
        문자열을 float으로 변환. 실패 시 로그에 에러 메시지 출력 후 None 반환.

        매개변수:
            text: 변환할 문자열 (예: "0.3")
            field_name: 에러 메시지에 표시할 필드 이름 (예: "X")
        """
        try:
            return float(text)
        except ValueError:
            self._append_log(f'{field_name} 값이 올바른 숫자가 아닙니다: "{text}"')
            return None

    # ============================================================
    #  유틸리티
    # ============================================================

    def _append_log(self, text):
        """로그 텍스트를 로그 영역에 추가."""
        self._log_area.append(text)

    def _add_input_row(self, parent_layout, label_text, default=''):
        """라벨 + 입력 필드를 가로로 배치한 행을 추가하고 입력 필드를 반환."""
        row = QHBoxLayout()
        label = QLabel(label_text)
        label.setFixedWidth(50)
        edit = QLineEdit(default)
        row.addWidget(label)
        row.addWidget(edit)
        parent_layout.addLayout(row)
        return edit
