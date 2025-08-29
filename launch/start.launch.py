from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='joy', executable='joy_node'),                 # Gamepad sürücüsü
        Node(package='mcontrolpkg', executable='F710'),             # Teleop → /motor_cmd
        Node(package='mcontrolpkg', executable='SerialBridge'),     # USB-CDC ↔ /encoder_data
    ])
