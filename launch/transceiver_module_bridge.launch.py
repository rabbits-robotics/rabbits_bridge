from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument(
        'device', default_value='/dev/ttyUSB0',
        description='トランシーバーモジュールの UART（Pi 5 の GPIO14/15 なら /dev/ttyAMA0）'))
    ld.add_action(DeclareLaunchArgument('baud', default_value='115200'))

    transceiver_module_bridge_node = Node(
        package='rabbits_bridge',
        executable='transceiver_module_bridge_node',
        name='transceiver_module_bridge_node',
        output='screen',
        parameters=[{
            'device': LaunchConfiguration('device'),
            'baud': LaunchConfiguration('baud'),
        }],
    )

    ld.add_action(transceiver_module_bridge_node)

    return ld
