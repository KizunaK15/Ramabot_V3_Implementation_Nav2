import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rama_navigation")
    pkg_sllidar = get_package_share_directory("sllidar_ros2")

    m5_port_arg = DeclareLaunchArgument(
        "m5_port",
        default_value="/dev/m5stack",
        description="Port serial M5Stack Core Grey (/dev/ttyUSB1 atau /dev/m5stack)"
    )
    lidar_port_arg = DeclareLaunchArgument(
        "lidar_port",
        default_value="/dev/rplidar",
        description="Port serial RPLidar A2M8 (/dev/ttyUSB0 atau /dev/rplidar)"
    )
    invert_yaw_arg = DeclareLaunchArgument(
        "invert_yaw",
        default_value="false",
        description="Set true jika arah yaw serial berlawanan dengan putaran LiDAR"
    )

    xacro_file = os.path.join(pkg_share, "urdf", "robot.urdf.xacro")
    robot_description_config = xacro.process_file(xacro_file, mappings={"use_ros2_control": "false"}).toxml()

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description_config,
            "use_sim_time": False
        }]
    )

    odom_bridge_node = Node(
        package="rama_navigation",
        executable="mapping_odom_bridge.py",
        name="mapping_odom_bridge",
        output="screen",
        parameters=[{
            "serial_port": LaunchConfiguration("m5_port"),
            "baud_rate": 115200,
            "odom_frame": "odom",
            "base_frame": "base_footprint",
            "invert_yaw": LaunchConfiguration("invert_yaw"),
            "yaw_scale": 1.0,
            "use_sim_time": False
        }]
    )

    sllidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sllidar, "launch", "sllidar_a2m8_launch.py")
        ),
        launch_arguments={
            "serial_port": LaunchConfiguration("lidar_port"),
            "serial_baudrate": "115200",
            "frame_id": "laser_frame",
            "inverted": "false",
            "angle_compensate": "true",
            "scan_mode": "Sensitivity",
            "topic_name": "/scan_raw"
        }.items()
    )

    foxglove_bridge_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        output="screen",
        parameters=[{
            "port": 8765,
            "address": "0.0.0.0",
            "send_buffer_limit": 10000000,
            "use_sim_time": False
        }]
    )

    scan_filter_node = Node(
        package="rama_navigation",
        executable="scan_body_filter.py",
        name="scan_body_filter",
        output="screen",
        parameters=[{
            "half_x": 0.30,
            "half_y": 0.265,
            "use_sim_time": False
        }]
    )

    return LaunchDescription([
        m5_port_arg,
        lidar_port_arg,
        invert_yaw_arg,
        robot_state_publisher_node,
        odom_bridge_node,
        sllidar_launch,
        scan_filter_node,
        foxglove_bridge_node
    ])
