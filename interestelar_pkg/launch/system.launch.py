from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    display_launch = PathJoinSubstitution([
        FindPackageShare('interestelar_pkg'), 'launch', 'display.launch.py',
    ])

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baudrate', default_value='9600'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(display_launch)),
        Node(
            package='interestelar_pkg',
            executable='n2yo_connect',
            name='n2yo_api',
            output='screen',
        ),
        Node(
            package='interestelar_pkg',
            executable='uart_bridge',
            name='uart_bridge',
            parameters=[{
                'port': LaunchConfiguration('serial_port'),
                'baud': LaunchConfiguration('baudrate'),
                'source': 'twist',
                'topic_in': '/hw/goto',
                'topic_cmd': '/hw/cmd',
                'topic_rx': '/hw/rx',
                'units': 'deg',
                'stamped': False,
            }],
            output='screen',
        ),
    ])