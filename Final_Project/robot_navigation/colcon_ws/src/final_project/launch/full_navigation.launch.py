"""
실제 로봇 자율주행에 필요한 모든 것을 한 번에 실행한다.

  1. micro_ros_agent (UDP 8888)        ESP32 <-> ROS2 연결: /scan, /encoder_counts, /cmd_vel
  2. pcb_robot_state_publisher          URDF static TF (base_footprint -> base_link -> base_scan ...)
  3. odom_dynamic_tf                    엔코더 -> /odom + TF odom -> base_footprint
  4. nav_bringup_final                  slam:=True  -> SLAM Toolbox (맵핑)
                                        slam:=False -> map_server + AMCL (저장된 지도로 위치 추정)
                                        + Nav2 (planner, MPPI controller, bt_navigator ...)
  5. rviz2 -d final_config.rviz

사용 예)
  맵핑:  ros2 launch final_project full_navigation.launch.py slam:=True
  주행:  ros2 launch final_project full_navigation.launch.py
         (map 기본값: ~/robot_navigation/colcon_ws/map/final_map.yaml)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    launch_dir = os.path.join(pkg_dir, 'launch')

    # 제출 규칙: map / rviz / BT 파일은 git clone 후 ~/robot_navigation/colcon_ws/ 아래에 둔다
    ws_dir = os.path.join(os.path.expanduser('~'), 'robot_navigation', 'colcon_ws')
    default_map = os.path.join(ws_dir, 'map', 'final_map.yaml')
    default_rviz = os.path.join(ws_dir, 'rviz', 'final_config.rviz')

    slam = LaunchConfiguration('slam')
    map_yaml = LaunchConfiguration('map')
    rviz_config = LaunchConfiguration('rviz_config')
    use_agent = LaunchConfiguration('use_agent')
    agent_port = LaunchConfiguration('agent_port')
    wheel_separation = LaunchConfiguration('wheel_separation')

    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='False',
                              description='True: SLAM 맵핑, False: 저장된 지도 + AMCL'),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz),
        DeclareLaunchArgument('use_agent', default_value='true',
                              description='micro_ros_agent 를 함께 실행할지'),
        DeclareLaunchArgument('agent_port', default_value='8888'),
        DeclareLaunchArgument('wheel_separation', default_value='0.145',
                              description='360° 회전 실험으로 보정한 유효 바퀴 간격'),

        # 1. micro-ROS Agent
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            arguments=['udp4', '--port', agent_port],
            output='screen',
            condition=IfCondition(use_agent),
        ),

        # 2. URDF static TF
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_dir, 'pcb_robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'false'}.items(),
        ),

        # 3. 엔코더 -> odom
        Node(
            package='final_project',
            executable='odom_dynamic_tf',
            output='screen',
            # 실습 로봇은 RL 엔코더 고장 → 왼쪽은 FL(0)만 사용. 정상 로봇이면 이 줄의 left_wheels 를 지운다.
            parameters=[{'wheel_separation': wheel_separation, 'left_wheels': [0]}],
        ),

        # 4. SLAM 또는 AMCL + Nav2
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_dir, 'nav_bringup_final.launch.py')),
            launch_arguments={
                'slam': slam,
                'map': map_yaml,
                'use_sim_time': 'false',
            }.items(),
        ),

        # 5. RViz2
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
