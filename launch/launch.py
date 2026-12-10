from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        # argumenty ktore mozna zmieniac z terminala: ros2 launch ... linear_speed:=0.1
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('linear_speed', default_value='0.2'),
        DeclareLaunchArgument('move_duration', default_value='1.0'),
        DeclareLaunchArgument('window_seconds', default_value='15.0'),

        Node(
            package='fossbot_click',
            executable='main',
            name='main',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'image_topic': LaunchConfiguration('image_topic'),
                'cmd_vel_topic': '/cmd_vel',
                'linear_speed': ParameterValue(LaunchConfiguration('linear_speed'), value_type=float),
                'move_duration': ParameterValue(LaunchConfiguration('move_duration'), value_type=float),
            }],
        ),

        Node(
            package='fossbot_click',
            executable='czujniki',
            name='czujniki',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'cmd_vel_topic': '/cmd_vel',
                'odom_topic': '/odom',
                'scan_topic': '/scan',
                'window_seconds': ParameterValue(LaunchConfiguration('window_seconds'), value_type=float),
            }],
        ),
    ])
