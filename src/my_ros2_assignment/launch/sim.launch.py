"""
sim.launch.py — Doosan E0509 시뮬레이션 환경 launch 파일

MoveIt2 + RViz + FakeSystem(mock_components)으로
실제 로봇 연결 없이 시뮬레이션을 실행한다.
dsr_moveit_config_e0509 패키지의 설정 파일을 사용.
"""

import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    # MoveIt2 설정 로드 (패키지명을 명시하여 올바르게 찾도록 함)
    moveit_config = (
        MoveItConfigsBuilder("e0509", "robot_description", "dsr_moveit_config_e0509")
        .robot_description(file_path="config/e0509.urdf.xacro")
        .robot_description_semantic(file_path="config/dsr.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    # MoveIt2 move_group 액션 서버
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )

    # RViz
    rviz_config = os.path.join(
        get_package_share_directory("dsr_moveit_config_e0509"), "launch", "moveit.rviz"
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
        ],
    )

    # Static TF: world → base_link
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "world", "base_link"],
    )

    # Robot State Publisher (TF 발행)
    # 리맵 없이 /joint_states를 직접 구독
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    # ros2_control (FakeSystem 하드웨어)
    # URDF에 FakeSystem이 정의되어 있으므로 robot_description을 전달
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution([
            FindPackageShare("dsr_moveit_config_e0509"),
            "config",
            "e0509.urdf.xacro",
        ]),
    ])
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    ros2_controllers_path = os.path.join(
        get_package_share_directory("dsr_moveit_config_e0509"),
        "config",
        "ros2_controllers.yaml",
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, ros2_controllers_path],
        output="both",
    )

    # Controller spawners
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    dsr_moveit_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["dsr_moveit_controller", "--controller-manager", "/controller_manager"],
    )

    return LaunchDescription([
        static_tf,
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        dsr_moveit_controller_spawner,
        move_group_node,
        rviz_node,
    ])
