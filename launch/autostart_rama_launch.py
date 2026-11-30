import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('rama_navigation')

    # Tahap 1 (t = 0s): Perangkat keras dasar (M5Stack Odometry, RPLIDAR, Filter, Foxglove)
    robot_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'robot_bringup_launch.py')
        )
    )

    # Tahap 2 (t = 4s): Stack Nav2 & AMCL setelah TF dan /scan stabil
    nav2_stack = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, 'launch', 'nav2_launch.py')
                )
            )
        ]
    )

    # Tahap 3 (t = 7s): Web Dashboard Navigasi Ruang Kelas (Port 8080)
    dashboard_node = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='rama_navigation',
                executable='room_nav_dashboard.py',
                name='room_nav_dashboard',
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        robot_bringup,
        nav2_stack,
        dashboard_node
    ])
