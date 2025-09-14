#! /usr/bin/env python3

import rclpy
from rclpy.node import Node
from dynamixel_sdk import *
import time
import math
from std_msgs.msg import Int64MultiArray, Float32MultiArray, Float64


# -----------------------------
# Dynamixel Register Addresses
# -----------------------------
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_DRIVE_MODE = 10
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
ADDR_POSITION_P_GAIN = 80
ADDR_POSITION_I_GAIN = 82
ADDR_POSITION_D_GAIN = 84
ADDR_PRESENT_LOAD = 126

PROTOCOL_VERSION = 2.0

DXL_ID_FRONT_LEFT = 1
DXL_ID_FRONT_RIGHT = 2
DXL_ID_REAR_LEFT = 3
DXL_ID_REAR_RIGHT = 4
DXL_IDs = [DXL_ID_FRONT_LEFT, DXL_ID_FRONT_RIGHT, DXL_ID_REAR_LEFT, DXL_ID_REAR_RIGHT]
BAUDRATE = 57600
DEVICENAME = '/dev/ttyUSB0'

TORQUE_ENABLE = 1
TORQUE_DISABLE = 0
EXT_POSITION_CONTROL_MODE = 4

# -----------------------------
# Init Port & Packet Handlers
# -----------------------------
portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)

if portHandler.openPort():
    print("Succeeded to open the port")
else:
    print("Failed to open the port")
    quit()

if portHandler.setBaudRate(BAUDRATE):
    print("Succeeded to change the baudrate")
else:
    print("Failed to change the baudrate")
    quit()

# Set operating mode for both motors
for dxl_id in DXL_IDs:
    # Disable torque first
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    
    dxl_comm_result, dxl_error = packetHandler.write1ByteTxRx(
        portHandler, dxl_id, ADDR_OPERATING_MODE, EXT_POSITION_CONTROL_MODE
    )
    if dxl_comm_result != COMM_SUCCESS:
        print("%s" % packetHandler.getTxRxResult(dxl_comm_result))
    elif dxl_error != 0:
        print("%s" % packetHandler.getRxPacketError(dxl_error))
    else:
        print(f"Operating mode changed to extended position control mode id:{dxl_id}")

# Set PID gains (the Dynamixel will handle the PID control)
for dxl_id in DXL_IDs:
    packetHandler.write2ByteTxRx(portHandler, dxl_id, ADDR_POSITION_P_GAIN, 750)
    packetHandler.write2ByteTxRx(portHandler, dxl_id, ADDR_POSITION_I_GAIN, 100)
    packetHandler.write2ByteTxRx(portHandler, dxl_id, ADDR_POSITION_D_GAIN, 350)
    print(f"Position gains set id:{dxl_id}")


# -----------------------------
# ROS2 Node
# -----------------------------
class DynamixelControlNode(Node):
    def __init__(self):
        super().__init__('dynamixel_control_node')

        # Position tracking for continuous rotation
        self.motor_front_left_target_position = 0  # In Dynamixel units
        self.motor_front_right_target_position = 0  # In Dynamixel units
        self.motor_rear_left_target_position = 0  # In Dynamixel units
        self.motor_rear_right_target_position = 0  # In Dynamixel units
        
        
        # Phase difference (30 degrees in Dynamixel units)
        self.phase_offset_dxl = deg_to_dxl(60)
        
        # Control parameters
        self.position_step_size = 50  # How much to increment position per update
        self.update_rate = 50  # Hz - how often to update positions
        self.velocity_scale_factor = 1.0  # Scale velocity to position step size
        
        self.last_cmd_time = 0
        self.cmd_timeout = 1.0  # Stop if no command received for 1 second
        self.start_time = time.time()

        self.data_front_target = 0
        self.data_rear_target = 0
        self.read_pose_front = 0
        self.read_pose_rear = 0

        # Velocity command subscriber
        self.velocity_subscriber = self.create_subscription(
            Int64MultiArray,
            "/moon_rover/cmd_vel",
            self.process_velocity_command,
            10
        )
        
        # Position data publisher
        self.position_publisher = self.create_publisher(
            Int64MultiArray,
            "/moon_rover/position_data",
            10
        )
        
        # Load data publisher
        self.load_publisher = self.create_publisher(
            Int64MultiArray,
            "/moon_rover/load_data",
            10
        )

        self.target_position_publisher = self.create_publisher(
            Float64,
            "/moon_rover/target_position",
            10
        )

        self.read_front_target = self.create_publisher(
            Float64,
            "/moon_rover/read_front_target",
            10
        )
        
        # Timer for continuous position updates
        self.control_timer = self.create_timer(1.0/self.update_rate, self.update_motor_positions)
        
        # Timer for publishing sensor data (at lower frequency)
        self.data_publish_timer = self.create_timer(0.1, self.publish_sensor_data)  # 10 Hz
        
        # Current velocity commands
        self.vel_left = 0
        self.vel_right = 0

    def process_velocity_command(self, msg):
        """Process incoming velocity commands"""
        self.last_cmd_time = time.time()
        velocity_command = msg.data
        
        if len(velocity_command) < 2:
            self.get_logger().warn("Velocity command must have at least 2 elements")
            return
            
        self.vel_left = velocity_command[0]
        self.vel_right = velocity_command[1]
        
        self.get_logger().info(f"New velocity command: Front={self.vel_front}, Rear={self.vel_rear}")

    def update_motor_positions(self):
        """Update motor target positions based on current velocity commands"""
        current_time = time.time()
        
        # Check for command timeout
        if current_time - self.last_cmd_time > self.cmd_timeout:
            self.vel_left = 0
            self.vel_right = 0

        # Calculate position increments based on velocities
        if self.vel_left != 0 or self.vel_right != 0:
            # Calculate position increments for each motor individually
            front_left_position_increment = int(self.vel_left * self.velocity_scale_factor * self.position_step_size)
            rear_right_position_increment = int(self.vel_right * self.velocity_scale_factor * self.position_step_size)
            
            # Update target positions
            self.motor_front_left_target_position += front_left_position_increment
            self.motor_rear_right_target_position += rear_right_position_increment
            self.data_front_target = self.motor_front_left_target_position
            self.data_rear_target = self.motor_rear_right_target_position
            
            # Keep positions within valid range (0 to MAX_POSITION_VALUE)
            self.motor_front_left_target_position = self.motor_front_left_target_position
            self.motor_rear_left_target_position = (self.motor_front_left_target_position - 252)
            
            self.motor_rear_right_target_position = self.motor_rear_right_target_position
            self.motor_front_right_target_position = (self.motor_front_right_target_position - 252)

            # Send position commands to motors
            self.set_goal_position(DXL_ID_FRONT_LEFT, int(self.motor_front_left_target_position))
            self.set_goal_position(DXL_ID_REAR_RIGHT, int(self.motor_rear_right_target_position))
            self.set_goal_position(DXL_ID_FRONT_RIGHT, int(self.motor_front_right_target_position))
            self.set_goal_position(DXL_ID_REAR_LEFT, int(self.motor_rear_left_target_position))
            
            self.get_logger().debug(f"Motor positions: Front={self.motor_front_left_target_position}, Rear={self.motor_rear_right_target_position}, Front Right={self.motor_front_right_target_position}, Rear Left={self.motor_rear_left_target_position}")

    def set_goal_position(self, dxl_id, goal_position):
        """Set goal position for a specific motor"""
        dxl_comm_result, dxl_error = packetHandler.write4ByteTxRx(
            portHandler, dxl_id, ADDR_GOAL_POSITION, goal_position
        )
        if dxl_comm_result != COMM_SUCCESS:
            self.get_logger().error(f"Failed to set position for motor {dxl_id}: {packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            self.get_logger().error(f"Motor {dxl_id} error: {packetHandler.getRxPacketError(dxl_error)}")

    def read_positions(self):
        """Read current positions from both motors with signed conversion"""
        positions = []
        
        for dxl_id in DXL_IDs:
            pos, dxl_comm_result, dxl_error = packetHandler.read4ByteTxRx(
                portHandler, dxl_id, ADDR_PRESENT_POSITION
            )
            if dxl_comm_result == COMM_SUCCESS and dxl_error == 0:
                # Handle signed 32-bit position data
                if pos > 2147483647:  # Convert from unsigned to signed 32-bit
                    pos = pos - 4294967296
                positions.append(pos)
                if dxl_id == DXL_ID_FRONT_LEFT:
                    self.read_pose_front_left    = pos
                if dxl_id == DXL_ID_FRONT_RIGHT:
                    self.read_pose_front_right = pos
                if dxl_id == DXL_ID_REAR_LEFT:
                    self.read_pose_rear_left = pos
                if dxl_id == DXL_ID_REAR_RIGHT:
                    self.read_pose_rear_right = pos

            else:
                positions.append(0)  # Default value on error
                self.get_logger().warn(f"Failed to read position from motor {dxl_id}")
        
        return positions

    def read_loads(self):
        """Read current load from both motors with signed conversion and return absolute values"""
        loads = []
        for dxl_id in DXL_IDs:
            load, dxl_comm_result, dxl_error = packetHandler.read2ByteTxRx(
                portHandler, dxl_id, ADDR_PRESENT_LOAD
            )
            if dxl_comm_result == COMM_SUCCESS and dxl_error == 0:
                # Handle signed 16-bit load data
                if load > 32767:  # Convert from unsigned to signed 16-bit
                    load = load - 65536
                
                # Convert negative values to positive (absolute value)
                load = abs(load)
                loads.append(load)
            else:
                loads.append(0)  # Default value on error
                self.get_logger().warn(f"Failed to read load from motor {dxl_id}")
        return loads

    def publish_sensor_data(self):
        """Publish position and load data"""
        # Read and publish position data
        positions = self.read_positions()
        position_msg = Int64MultiArray()
        position_msg.data = positions
        self.position_publisher.publish(position_msg)
        
        # Read and publish load data
        loads = self.read_loads()
        load_msg = Int64MultiArray()
        load_msg.data = loads
        self.load_publisher.publish(load_msg)
        
        self.get_logger().debug(f"Published - Positions: {positions}, Loads: {loads}")

        target_position_front_msg = Float64()
        target_position_front_msg.data = (self.data_front_target % 4096 ) * 360 / 4096
        self.target_position_publisher.publish(target_position_front_msg)
        front_pose_data = Float64()
        front_pose_data.data = (self.read_pose_front % 4096 ) * 360 / 4096
        self.read_front_target.publish(front_pose_data)


    def initialize_positions(self):
        """Initialize target positions to current motor positions"""
        current_positions = self.read_positions()
        if len(current_positions) >= 2:
            self.motor_front_target_position = current_positions[0]
            self.motor_rear_target_position = current_positions[1]
        
        print(f"Initialized positions: Front={self.motor_front_target_position}, Rear={self.motor_rear_target_position}")

    def enable_torque(self):
        """Enable torque for all motors"""
        for dxl_id in DXL_IDs:
            dxl_comm_result, dxl_error = packetHandler.write1ByteTxRx(
                portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE
            )
            if dxl_comm_result == COMM_SUCCESS and dxl_error == 0:
                print(f"Dynamixel has been successfully connected id:{dxl_id}")
            else:
                print(f"Failed to enable torque for motor {dxl_id}")

    def disable_torque(self):
        """Disable torque for all motors"""
        for dxl_id in DXL_IDs:
            dxl_comm_result, dxl_error = packetHandler.write1ByteTxRx(
                portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE
            )
            if dxl_comm_result == COMM_SUCCESS and dxl_error == 0:
                print(f"Torque is Disabled id:{dxl_id}")

    def set_pid_gains(self, p, i, d):
        """Set PID gains for all motors"""
        for dxl_id in DXL_IDs:
            packetHandler.write2ByteTxRx(portHandler, dxl_id, ADDR_POSITION_P_GAIN, p)
            packetHandler.write2ByteTxRx(portHandler, dxl_id, ADDR_POSITION_I_GAIN, i)
            packetHandler.write2ByteTxRx(portHandler, dxl_id, ADDR_POSITION_D_GAIN, d)
            print(f"PID gains set to P:{p}, I:{i}, D:{d} for motor id:{dxl_id}")


# -----------------------------
# Helper Functions
# -----------------------------
def deg_to_dxl(deg):
    """Convert degrees to Dynamixel position units"""
    return int(deg * 4096 / 360)

def dxl_to_deg(dxl_pos):
    """Convert Dynamixel position units to degrees"""
    return (dxl_pos * 360) / 4096


# -----------------------------
# Main
# -----------------------------
def main(args=None):
    rclpy.init(args=args)
    node = DynamixelControlNode()
    
    # Initialize motors
    node.disable_torque()
    node.enable_torque()
    node.initialize_positions()
    
    print("Dynamixel Control Node started.")
    print("Subscribing to: /moon_rover/cmd_vel")
    print("Publishing to: /moon_rover/position_data and /moon_rover/load_data")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("Shutting down safely...")
    finally:
        node.disable_torque()
        portHandler.closePort()
        rclpy.shutdown()


if __name__ == "__main__":
    main()