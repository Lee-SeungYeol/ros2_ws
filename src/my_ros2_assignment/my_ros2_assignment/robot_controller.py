"""
robot_controller.py — 로봇 제어 모듈

[ 이 파일이 하는 일 ]
pymoveit2 라이브러리를 사용하여 Doosan E0509 로봇팔을 제어한다.
MoveIt2의 move_group 액션 서버에 연결하여 모션 플래닝(경로 계획)과 실행을 수행.

[ 핵심 라이브러리 설명 ]
- rclpy: ROS2의 Python 클라이언트 라이브러리. ROS2 노드를 만들고 통신할 때 사용.
         비유: 전화기 — ROS2 네트워크에서 메시지를 주고받는 도구.
- pymoveit2: MoveIt2를 Python에서 쉽게 사용하게 해주는 라이브러리.
             MoveIt2는 로봇의 '내비게이션' 역할 — 목표 좌표를 주면 경로를 계산.
- tf2_ros: 로봇 각 링크(관절 사이 부품)의 좌표를 실시간으로 추적하는 시스템.
           비유: GPS — 로봇 팔 끝이 지금 어디에 있는지 알려줌.

[ 사용법 ]
    controller = RobotController()
    executor.add_node(controller)
    controller.move_to_xyz(0.3, 0.0, 0.5)  # (x=30cm, y=0, z=50cm)으로 이동
"""

from typing import Optional, Callable, List

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from tf2_ros import Buffer, TransformListener
from pymoveit2 import MoveIt2


# ============================================================
#  Doosan E0509 로봇 설정값
#  - 이 값들은 doosan-robot2 패키지의 SRDF/URDF에서 정의된 것과 일치해야 함
#  - 확인 방법: cat <ros2_ws>/src/doosan-robot2/dsr_moveit2/
#               dsr_moveit_config_e0509/config/dsr.srdf
# ============================================================

# 관절(joint) 이름 목록 — Doosan E0509는 6축 로봇이므로 관절이 6개
# joint_1~6은 URDF 파일에 정의된 이름 (바꾸면 안 됨)
JOINT_NAMES = [
    "joint_1",  # 1번 관절: 베이스 회전 (좌우로 돌아감)
    "joint_2",  # 2번 관절: 어깨 (위아래로 움직임)
    "joint_3",  # 3번 관절: 팔꿈치 (접고 펴기)
    "joint_4",  # 4번 관절: 손목 회전 1
    "joint_5",  # 5번 관절: 손목 회전 2
    "joint_6",  # 6번 관절: 손목 회전 3 (맨 끝)
]

# move_group 이름: SRDF에서 <group name="manipulator"> 로 정의됨
# MoveIt2가 어떤 관절들을 하나의 그룹으로 묶어서 제어할지 결정
MOVE_GROUP_NAME = "manipulator"

# 엔드이펙터(말단) 링크 이름: SRDF에서 <chain tip_link="tool0"/>로 정의됨
# MoveIt2가 이 링크의 위치를 목표 좌표에 맞추려고 경로를 계산함
END_EFFECTOR_LINK = "link_6"

# Doosan E0509 로봇팔의 작업 범위 (미터 단위, 대략적인 값)
# 실제 범위는 관절 각도 제한에 따라 달라지지만, 입력값 검증용 참고값
# E0509: 최대 도달 거리 약 0.9m, 높이 약 1.12m
WORKSPACE_LIMIT = 1.0  # 베이스에서 1m 이상 떨어진 좌표는 도달 불가능할 확률 높음


class RobotController(Node):
    """
    Doosan E0509 로봇팔 제어 클래스.

    [ ROS2 Node란? ]
    ROS2에서 '노드'는 하나의 독립적인 프로그램 단위.
    비유: 회사의 한 부서 — 각 부서가 이메일(토픽)로 소통하듯,
    각 노드가 ROS2 메시지로 소통한다.

    [ 이 클래스가 하는 일 ]
    1. MoveIt2에 연결하여 로봇을 제어
    2. 현재 관절 각도 조회 (get_joint_positions)
    3. 현재 엔드이펙터 위치 조회 (get_ee_position)
    4. 목표 좌표로 이동 — 절대좌표/상대좌표 (move_to_xyz)
    5. 속도/가속도 설정 (set_velocity_scaling, set_acceleration_scaling)
    6. GUI에 상태를 알려주는 콜백 시스템

    [ 실행 예시 ]
    # my_node.py에서 이렇게 사용됨:
    robot = RobotController()           # 노드 생성
    executor.add_node(robot)            # executor에 등록 (메시지 수신 시작)
    robot.set_velocity_scaling(0.3)     # 속도 30%로 설정
    robot.move_to_xyz(0.3, 0.0, 0.5)   # x=30cm, y=0cm, z=50cm 으로 이동
    """

    def __init__(self):
        # ── ROS2 노드 생성 ──
        # super().__init__('이름'): 부모 클래스(Node)의 생성자 호출
        # 'robot_controller'라는 이름으로 ROS2 네트워크에 등록
        # 다른 노드에서 이 이름으로 이 노드를 찾을 수 있음
        super().__init__('robot_controller')
        self.get_logger().info('로봇 컨트롤러 노드 시작...')

        # ── 콜백 그룹 설정 ──
        # ReentrantCallbackGroup: 여러 콜백(이벤트 처리 함수)이 동시에 실행 가능
        # 기본 MutuallyExclusiveCallbackGroup은 한번에 하나만 실행됨
        # pymoveit2가 동시에 여러 요청을 보내야 하므로 Reentrant가 필요
        self._callback_group = ReentrantCallbackGroup()

        # ── MoveIt2 객체 생성 ──
        # MoveIt2: 로봇의 '내비게이션 시스템'
        # 목표 좌표를 주면 → 각 관절을 얼마나 움직여야 하는지 계산 → 실행
        # 내부적으로 /move_group 액션 서버에 연결됨
        self._moveit2 = MoveIt2(
            node=self,                            # 이 노드를 통해 ROS2 통신
            joint_names=JOINT_NAMES,              # 제어할 관절 이름 목록
            base_link_name="base_link",           # 로봇 바닥(고정점) 링크 이름
            end_effector_name=END_EFFECTOR_LINK,  # 로봇 팔 끝 링크 이름
            group_name=MOVE_GROUP_NAME,           # MoveIt2 관절 그룹 이름
            callback_group=self._callback_group,  # 동시 실행 허용 콜백 그룹
        )

        # ── TF2 리스너 ──
        # TF2: ROS2의 좌표 변환 시스템 — 로봇 각 부분의 위치를 추적
        # Buffer: 최근 좌표 변환 데이터를 저장하는 버퍼
        # TransformListener: /tf 토픽을 구독하여 Buffer에 데이터를 자동 저장
        # → get_ee_position()에서 base_link → link_6 변환을 조회할 때 사용
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ── 속도 / 가속도 기본값 ──
        # 0.0 ~ 1.0 사이의 비율 (비유: 자동차 속도 제한)
        # 0.1 = 최대의 10% (안전하지만 느림), 1.0 = 최대 (빠르지만 위험)
        self._max_velocity_scaling = 0.5
        self._max_acceleration_scaling = 0.5

        # ── 이동 상태 ──
        self._is_moving = False

        # ── GUI 연동용 콜백 함수들 ──
        # 콜백(callback): "나중에 호출해줘"라고 등록해두는 함수
        # GUI에서 이 함수들을 등록하면, 로봇 상태가 바뀔 때 GUI에 알림
        self._on_motion_started: Optional[Callable] = None
        self._on_motion_completed: Optional[Callable] = None
        self._on_motion_failed: Optional[Callable] = None
        self._on_log: Optional[Callable[[str], None]] = None

        self.get_logger().info('로봇 컨트롤러 초기화 완료!')

    # ============================================================
    #  속도 / 가속도 설정
    # ============================================================

    def set_velocity_scaling(self, scaling: float):
        """
        로봇 이동 최대 속도 비율을 설정한다.

        매개변수:
            scaling: 0.0 ~ 1.0 사이의 값
                     예) 0.1 = 최대 속도의 10%, 0.5 = 50%, 1.0 = 100%

        범위 밖의 값은 자동으로 클램프(제한)됨:
            - 0 이하 → 0.01 (최소값, 0이면 안 움직이므로)
            - 1 이상 → 1.0 (최대값)

        사용 예:
            robot.set_velocity_scaling(0.3)   # 속도 30%
            robot.set_velocity_scaling(5.0)   # → 자동으로 1.0(100%)으로 제한됨
            robot.set_velocity_scaling(-1.0)  # → 자동으로 0.01(1%)로 제한됨
        """
        self._max_velocity_scaling = max(0.01, min(1.0, scaling))
        self._log(f'속도 설정: {self._max_velocity_scaling:.0%}')

    def set_acceleration_scaling(self, scaling: float):
        """
        로봇 이동 최대 가속도 비율을 설정한다.
        가속도: 속도가 얼마나 빨리 변하는지 (높을수록 급출발/급정지)

        매개변수:
            scaling: 0.0 ~ 1.0 사이의 값
                     예) 0.1 = 부드러운 가감속, 1.0 = 급가감속

        사용 예:
            robot.set_acceleration_scaling(0.3)  # 부드럽게
        """
        self._max_acceleration_scaling = max(0.01, min(1.0, scaling))
        self._log(f'가속도 설정: {self._max_acceleration_scaling:.0%}')

    # ============================================================
    #  현재 상태 조회
    # ============================================================

    def get_joint_positions(self) -> Optional[List[float]]:
        """
        현재 6개 관절의 각도를 조회한다.

        [ 동작 원리 ]
        pymoveit2가 /joint_states 토픽을 자동 구독하여 최신 관절 데이터를 저장.
        이 함수는 저장된 데이터를 읽어서 반환할 뿐 (네트워크 요청 없음, 빠름).

        [ /joint_states 토픽이란? ]
        로봇 드라이버(dsr_controller2)가 주기적으로 발행하는 메시지.
        내용: 각 관절의 현재 각도(position), 속도(velocity), 힘(effort).

        반환값:
            [j1, j2, j3, j4, j5, j6] — 라디안(radian) 값의 리스트
            라디안: 각도 단위 (180도 = π ≈ 3.14 라디안)
            또는 아직 데이터를 못 받았으면 None

        사용 예:
            joints = robot.get_joint_positions()
            if joints:
                import math
                print(f"관절1: {math.degrees(joints[0]):.1f}도")
                # 출력 예: "관절1: 45.0도"
        """
        if self._moveit2.joint_state and self._moveit2.joint_state.position:
            return list(self._moveit2.joint_state.position)
        return None

    def get_ee_position(self) -> Optional[dict]:
        """
        현재 엔드이펙터(로봇 팔 끝)의 절대 좌표를 조회한다.
        base_link(로봇 바닥) 기준의 (x, y, z) 좌표를 반환.

        [ 동작 원리 ]
        TF2가 /tf 토픽에서 수신한 변환(transform) 데이터를 사용.
        base_link → link_6 까지의 좌표 변환을 계산하여 최종 위치를 알려줌.

        [ 좌표계 ]
        x: 로봇 앞쪽 (+) / 뒤쪽 (-)
        y: 로봇 왼쪽 (+) / 오른쪽 (-)
        z: 위쪽 (+) / 아래쪽 (-)
        단위: 미터 (m)

        반환값:
            {'x': float, 'y': float, 'z': float}
            또는 아직 TF 데이터가 없으면 None

        사용 예:
            pos = robot.get_ee_position()
            if pos:
                print(f"x={pos['x']:.3f}m, y={pos['y']:.3f}m, z={pos['z']:.3f}m")
                # 출력 예: "x=0.300m, y=0.000m, z=0.500m"
        """
        try:
            transform = self._tf_buffer.lookup_transform(
                'base_link', 'link_6', rclpy.time.Time()
            )
            t = transform.transform.translation
            return {'x': t.x, 'y': t.y, 'z': t.z}
        except Exception:
            return None

    @property
    def is_moving(self) -> bool:
        """로봇이 현재 움직이는 중인지 여부."""
        return self._is_moving

    # ============================================================
    #  이동 명령
    # ============================================================

    def move_to_xyz(self, x: float, y: float, z: float, relative: bool = False):
        """
        목표 좌표로 엔드이펙터(로봇 팔 끝)를 이동시킨다.

        매개변수:
            x, y, z:  목표 좌표 (미터 단위)
            relative: False = 절대좌표 (base_link 기준, 기본값)
                      True  = 상대좌표 (현재 위치에서 얼마나 이동할지)

        [ 절대좌표 vs 상대좌표 ]
        절대좌표: "x=0.3, y=0, z=0.5 위치로 가라" (지도상의 좌표)
        상대좌표: "지금 위치에서 x방향으로 0.1m 더 가라" (방향+거리)

        [ 입력값 범위 ]
        좌표: 각 축 -1.0 ~ 1.0m (로봇 작업 범위)
        범위 밖의 좌표를 입력하면 플래닝 실패(FAILURE) 발생 가능

        [ 동작 흐름 ]
        1. 입력값 검증 (숫자인지, 범위 안인지)
        2. 상대좌표면 → 현재 위치 + 입력값 = 절대좌표로 변환
        3. MoveIt2에 목표 좌표 전달 → 경로 계획(플래닝)
        4. 계획된 경로대로 로봇 이동 실행
        5. 완료/실패 콜백 호출

        사용 예:
            robot.move_to_xyz(0.3, 0.0, 0.5)             # 절대좌표 이동
            robot.move_to_xyz(0.1, 0.0, 0.0, relative=True)  # 현재 위치에서 x+0.1m
        """
        # ── 이미 움직이는 중이면 거부 ──
        if self._is_moving:
            self._log('이미 이동 중입니다. 현재 이동이 끝날 때까지 기다리세요.')
            return

        # ── 입력값 검증 ──
        for name, val in [('x', x), ('y', y), ('z', z)]:
            if not isinstance(val, (int, float)):
                self._log(f'오류: {name} 값이 숫자가 아닙니다 ({val})')
                if self._on_motion_failed:
                    self._on_motion_failed(f'{name} 값이 숫자가 아닙니다')
                return

        # ── 상대좌표 → 절대좌표 변환 ──
        if relative:
            current = self.get_ee_position()
            if current is None:
                self._log('현재 위치를 알 수 없어 상대좌표 이동 불가')
                if self._on_motion_failed:
                    self._on_motion_failed('현재 위치를 알 수 없음')
                return
            target_x = current['x'] + x
            target_y = current['y'] + y
            target_z = current['z'] + z
            self._log(
                f'상대좌표 이동: ({x:+.3f}, {y:+.3f}, {z:+.3f}) '
                f'→ 목표({target_x:.3f}, {target_y:.3f}, {target_z:.3f})'
            )
        else:
            target_x, target_y, target_z = x, y, z
            self._log(f'절대좌표 이동: 목표({target_x:.3f}, {target_y:.3f}, {target_z:.3f})')

        # ── 좌표 범위 경고 ──
        # 로봇 도달 범위를 벗어나면 플래닝이 실패할 확률이 높음
        dist = (target_x**2 + target_y**2 + target_z**2) ** 0.5
        if dist > WORKSPACE_LIMIT:
            self._log(
                f'경고: 목표 거리({dist:.2f}m)가 작업 범위({WORKSPACE_LIMIT}m)를 초과합니다. '
                f'플래닝이 실패할 수 있습니다.'
            )
        if target_z < 0:
            self._log('경고: z좌표가 음수입니다. 로봇 아래쪽은 도달 불가능할 수 있습니다.')

        # ── 이동 시작 ──
        self._is_moving = True
        if self._on_motion_started:
            self._on_motion_started()

        try:
            # MoveIt2에 속도/가속도 설정 적용
            self._moveit2.max_velocity = self._max_velocity_scaling
            self._moveit2.max_acceleration = self._max_acceleration_scaling

            # MoveIt2에 목표 위치 전달 → 경로 계획 + 실행 요청
            # position: 목표 (x, y, z) 좌표
            # quat_xyzw: 목표 자세(회전). [0,0,0,1] = 회전 없음 (단위 쿼터니언)
            #   쿼터니언: 3D 회전을 표현하는 방법. [x,y,z,w] 형식. w=1이면 회전 없음.
            # tolerance_position: 위치 허용 오차 (0.01m = 1cm)
            # tolerance_orientation: 자세 허용 오차 (3.14rad ≈ 180도 = 아무 자세나 OK)
            #   → 우리는 위치만 중요하고 자세(팔 끝이 어느 방향을 향하는지)는 신경 안 씀
            self._moveit2.move_to_pose(
                position=[target_x, target_y, target_z],
                quat_xyzw=[0.0, 0.0, 0.0, 1.0],
                tolerance_position=0.01,
                tolerance_orientation=3.14,
            )

            # 이동 완료까지 대기 (블로킹 — 이 줄에서 멈춤)
            self._moveit2.wait_until_executed()

            self._log('이동 완료!')
            if self._on_motion_completed:
                self._on_motion_completed()

        except Exception as e:
            error_msg = f'이동 실패: {str(e)}'
            self._log(error_msg)
            if self._on_motion_failed:
                self._on_motion_failed(error_msg)
        finally:
            # 성공이든 실패든 이동 상태를 False로 복원
            self._is_moving = False

    # ============================================================
    #  GUI 연동용 콜백 등록
    #  - GUI(main_window.py)에서 이 함수들을 호출하여 콜백을 등록
    #  - 로봇 상태가 바뀔 때 등록된 함수가 자동 호출됨
    # ============================================================

    def set_on_motion_started(self, callback: Callable):
        """이동 시작 시 호출될 함수를 등록."""
        self._on_motion_started = callback

    def set_on_motion_completed(self, callback: Callable):
        """이동 완료 시 호출될 함수를 등록."""
        self._on_motion_completed = callback

    def set_on_motion_failed(self, callback: Callable[[str], None]):
        """이동 실패 시 호출될 함수를 등록. 에러 메시지가 인자로 전달됨."""
        self._on_motion_failed = callback

    def set_on_log(self, callback: Callable[[str], None]):
        """로그 메시지 발생 시 호출될 함수를 등록. 로그 문자열이 인자로 전달됨."""
        self._on_log = callback

    # ============================================================
    #  내부 유틸리티
    # ============================================================

    def _log(self, message: str):
        """
        로그 메시지를 출력한다.
        1) ROS2 로거 → 터미널에 출력
        2) GUI 콜백 → GUI 로그 창에 출력
        """
        self.get_logger().info(message)
        if self._on_log:
            self._on_log(message)
