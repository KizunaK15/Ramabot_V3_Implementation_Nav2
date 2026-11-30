import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('rama_navigation')

    robot_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'robot_bringup_launch.py')
        )
    )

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

    dashboard_node = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='rama_navigation',
                executable='room_nav_dashboard.py',
                name='room_nav_dashboard',
                arguments=[
                    '--host', '0.0.0.0',
                    '--port', '8080',
                    '--auto-cert',
                ],
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        robot_bringup,
        nav2_stack,
        dashboard_node
    ])
