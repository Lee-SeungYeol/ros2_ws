"""
my_node.py — 프로그램 엔트리포인트 (시작 파일)

실행: ros2 run my_ros2_assignment my_node

[ 이 파일이 하는 일 ]
1. 시뮬레이션 환경(MoveIt2 + RViz + FakeSystem)을 자동 실행
2. ROS2 시스템을 켜고
3. 로봇 제어 노드(RobotController)를 만들고
4. ROS2를 백그라운드 스레드에서 실행하고
5. PyQt5 GUI 창을 띄운다

[ 프로그램 구조 ]
메인 스레드:  시뮬레이션 launch → rclpy.init → RobotController 생성 → GUI 실행
백그라운드:   executor.spin (ROS2 메시지 처리)
서브프로세스: sim.launch.py (MoveIt2 + RViz + FakeSystem)
"""

import sys
import os
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from PyQt5.QtWidgets import QApplication
from PyQt5.QtGui import QFont, QFontDatabase

from my_ros2_assignment.robot_controller import RobotController
from my_ros2_assignment.gui.main_window import MainWindow


def run_ros2_spin(executor):
    """ROS2 executor를 백그라운드 스레드에서 실행."""
    try:
        executor.spin()
    except Exception:
        pass


def main():
    # ── 1) 시뮬레이션 환경 실행 (우리 패키지의 sim.launch.py) ──
    print('[my_node] 시뮬레이션 환경 실행 중... (MoveIt2 + RViz)')
    sim_proc = subprocess.Popen(
        ['ros2', 'launch', 'my_ros2_assignment', 'sim.launch.py'],
        preexec_fn=os.setsid,
    )
    print('[my_node] 시뮬레이션 초기화 대기 중 (8초)...')
    time.sleep(8)

    # ── 2) ROS2 시스템 켜기 ──
    rclpy.init(args=None)

    # ── 3) 로봇 제어 노드 생성 ──
    robot = RobotController()
    robot.get_logger().info('=== my_node 실행 성공! ===')

    # ── 4) ROS2 백그라운드 실행 ──
    executor = MultiThreadedExecutor()
    executor.add_node(robot)
    ros2_thread = threading.Thread(target=run_ros2_spin, args=(executor,), daemon=True)
    ros2_thread.start()

    # ── 5) GUI 창 띄우기 ──
    app = QApplication(sys.argv)

    # 한글 폰트 설정
    korean_fonts = ['Malgun Gothic', 'NanumGothic', 'Noto Sans CJK KR', 'UnDotum', 'Gulim']
    font_db = QFontDatabase()
    available = font_db.families()
    for name in korean_fonts:
        if name in available:
            app.setFont(QFont(name, 10))
            break

    window = MainWindow(robot)
    window.show()
    exit_code = app.exec_()

    # ── 6) 정리 ──
    print('[my_node] 종료 중...')
    try:
        os.killpg(os.getpgid(sim_proc.pid), signal.SIGTERM)
        sim_proc.wait(timeout=5)
    except Exception:
        try:
            os.killpg(os.getpgid(sim_proc.pid), signal.SIGKILL)
        except Exception:
            pass

    robot.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
