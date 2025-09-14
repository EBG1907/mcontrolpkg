from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Joystick sürücüsü
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen'
        ),

        # F710 teleop node (senin yazdığın kod)
        Node(
            package='mcontrolpkg',
            executable='F710yeni',
            name='f710_teleop',
            output='screen'
        ),

        # Dynamixel kontrol node
        Node(
            package='mcontrolpkg',
            executable='dynamixel',
            name='dynamixel_control',
            output='screen'
        ),
    ])
