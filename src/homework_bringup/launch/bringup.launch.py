from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
def generate_launch_description():
    serial_arg=DeclareLaunchArgument('serial',default_value='/dev/ttyUSB0')
    config_path=os.path.join(
        get_package_share_directory('homework_bringup'),
        'congif'
        'config.yaml'
    )
    return LaunchDescription([
        Node(
            package="auto_aim",
            executable="aim_node",
            name="auto_aim_node",
            output="screen",
            emulate_tty=True,
            parameters=[config_path,{'serial_port':LaunchConfiguration('serial')}]
        )
    ])