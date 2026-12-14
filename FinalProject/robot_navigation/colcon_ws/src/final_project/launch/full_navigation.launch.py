"""실제 PCB 로봇 자율주행 - 단일 명령어 실행.

  ros2 launch final_project full_navigation.launch.py

실행 항목:
  1) micro-ROS Agent (UDP 8888)      -- start_agent:=false 로 끌 수 있음
  2) pcb_robot_state_publisher       -- Static TF (base_footprint -> base_link -> base_scan)
  3) odom_dynamic_tf                 -- /odom -> Dynamic TF (odom -> base_footprint)
  4) nav_bringup_final               -- map_server + AMCL + Nav2 (MPPI, 커스텀 BT)
  5) rviz2 -d final_config.rviz

map / rviz / bt 파일은 git clone 후 아래 위치로 cp 한다 (README 참고):
  ~/robot_navigation/colcon_ws/map/final_map.yaml (+ .pgm)
  ~/robot_navigation/colcon_ws/rviz/final_config.rviz
  ~/robot_navigation/colcon_ws/behavior_trees/nav_to.xml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    ws_dir = os.path.expanduser('~/robot_navigation/colcon_ws')

    map_yaml = LaunchConfiguration('map')
    rviz_config = LaunchConfiguration('rviz_config')
    bt_xml = LaunchConfiguration('bt_xml')
    start_agent = LaunchConfiguration('start_agent')

    declare_args = [
        DeclareLaunchArgument(
            'map', default_value=os.path.join(ws_dir, 'map', 'final_map.yaml')),
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(ws_dir, 'rviz', 'final_config.rviz')),
        DeclareLaunchArgument(
            'bt_xml', default_value=os.path.join(ws_dir, 'behavior_trees', 'nav_to.xml')),
        DeclareLaunchArgument('start_agent', default_value='true'),
    ]

    # 1) micro-ROS Agent
    agent = ExecuteProcess(
        cmd=['ros2', 'run', 'micro_ros_agent', 'micro_ros_agent',
             'serial', '--dev', '/dev/ttyUSB0', '-b', '921600'],
        output='screen',
        condition=IfCondition(start_agent),
    )

    # 2) Static TF (URDF)
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'pcb_robot_state_publisher.launch.py')))

    # 3) /odom -> Dynamic TF
    odom_tf = Node(
        package='final_project',
        executable='odom_dynamic_tf',
        name='odom_dynamic_tf',
        output='screen',
    )

    # 4) Nav2 (localization + navigation)
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'nav_bringup_final.launch.py')),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': 'false',
            'autostart': 'true',
            'bt_xml': bt_xml,
        }.items(),
    )

    # 5) RViz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    return LaunchDescription(
        declare_args + [agent, robot_state_publisher, odom_tf, nav2, rviz])
