#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import Empty
import subprocess
import time
import math

class JoystickTeleopNode(Node):
    def __init__(self):
        super().__init__('joystick_teleop_node')
        
        self.declare_parameter('max_vel', 2.0)
        self.declare_parameter('yaw_vel', 10.0)
        self.declare_parameter('deadzone_raw', 5000.0)
        self.declare_parameter('turbo_linear_k', 2.0)
        self.declare_parameter('turbo_yaw_k', 4.5)
        
        self.max_vel = self.get_parameter('max_vel').value
        self.yaw_vel = self.get_parameter('yaw_vel').value
        self.deadzone_raw = self.get_parameter('deadzone_raw').value
        self.turbo_linear_k = self.get_parameter('turbo_linear_k').value
        self.turbo_yaw_k = self.get_parameter('turbo_yaw_k').value
        
        # Deadzone converted to the -1.0 to 1.0 range (since joy node normalizes 32767 to 1.0)
        self.deadzone = self.deadzone_raw / 32767.0
        
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.cmd_takeoff_pub = self.create_publisher(Empty, '/cmd_takeoff', 10)
        
        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_cb, 10)
        self.mocap_sub = self.create_subscription(PoseStamped, '/mocap/pose', self.mocap_cb, 10)
        
        self.last_button_7 = 0
        self.last_button_6 = 0
        self.land_process = None
        self.is_landing = False
        
        # State variables for continuous publishing
        self.current_z = None
        self.target_z = None
        self.cmd_x = 0.0
        self.cmd_y = 0.0
        self.cmd_z_vel = 0.0
        self.cmd_yaw = 0.0
        
        # 50Hz control loop
        self.timer = self.create_timer(0.02, self.control_loop)
        
        self.get_logger().info("Joystick Teleop Initialized!")
        
    def mocap_cb(self, msg: PoseStamped):
        self.current_z = msg.pose.position.z
        
    def apply_deadzone_and_scale(self, val):
        abs_val = abs(val)
        if abs_val < self.deadzone:
            return 0.0
        
        # Linearly map from deadzone to 1.0
        scale = (abs_val - self.deadzone) / (1.0 - self.deadzone)
        # Apply original sign
        return scale if val > 0 else -scale

    def joy_cb(self, msg: Joy):
        # We assume standard mapping where msg.axes has at least 6 elements, msg.buttons has at least 8.
        if len(msg.axes) < 6 or len(msg.buttons) < 8:
            return

        # ----------------------------------------------------
        # Button 7: Takeoff / Arm (rising edge only)
        # ----------------------------------------------------
        curr_button_7 = msg.buttons[7]
        if curr_button_7 == 1 and self.last_button_7 == 0:
            self.get_logger().info("Takeoff Button Pressed!")
            self.is_landing = False # Reset landing state so we can fly again
            self.cmd_takeoff_pub.publish(Empty())
        self.last_button_7 = curr_button_7
        
        # ----------------------------------------------------
        # Button 6: Land (rising edge only)
        # ----------------------------------------------------
        curr_button_6 = msg.buttons[6]
        if curr_button_6 == 1 and self.last_button_6 == 0:
            self.get_logger().info("Land Button Pressed! Executing land_drone.py...")
            if not self.is_landing:
                self.is_landing = True # Stop publishing to /cmd_vel to prevent command fighting
                self.land_process = subprocess.Popen(["ros2", "run", "cf_control", "land_drone"])
            else:
                self.get_logger().warn("Landing already in progress.")
        self.last_button_6 = curr_button_6

        # ----------------------------------------------------
        # Turbo Mode Check (Axis 5 > 0.0)
        # Axis 5 goes from -1.0 (unpressed) to 1.0 (fully pressed)
        # ----------------------------------------------------
        is_turbo = msg.axes[5] > 0.0
        
        lin_mult = self.turbo_linear_k if is_turbo else 1.0
        yaw_mult = self.turbo_yaw_k if is_turbo else 1.0

        # ----------------------------------------------------
        # Axis Mappings
        # ----------------------------------------------------
        # Axis 4: Negative -> +X, Positive -> -X
        val_x = self.apply_deadzone_and_scale(msg.axes[4])
        self.cmd_x = -val_x * self.max_vel * lin_mult
        
        # Axis 3: Negative -> +Y, Positive -> -Y
        val_y = self.apply_deadzone_and_scale(msg.axes[3])
        self.cmd_y = -val_y * self.max_vel * lin_mult
        
        # Axis 7: Negative -> +Z, Positive -> -Z (Z is treated as velocity here)
        val_z = self.apply_deadzone_and_scale(msg.axes[7])
        self.cmd_z_vel = -val_z * self.max_vel * lin_mult
        
        # Axis 0: Positive -> Clockwise (-Yaw), Negative -> Anti-clockwise (+Yaw)
        val_yaw = self.apply_deadzone_and_scale(msg.axes[0])
        self.cmd_yaw = -val_yaw * self.yaw_vel * yaw_mult

    def control_loop(self):
        # Stop publishing velocity commands if landing sequence is active
        if self.is_landing:
            return
            
        # Initialize target_z to current physical height to prevent jumps
        if self.target_z is None:
            if self.current_z is not None:
                self.target_z = self.current_z
            else:
                return # Wait for mocap data before doing anything
                
        # Integrate Z velocity into an absolute altitude setpoint
        self.target_z += self.cmd_z_vel * 0.02
        
        # Clamp altitude so it doesn't try to dig underground
        self.target_z = max(0.0, self.target_z)
        
        twist_msg = Twist()
        twist_msg.linear.x = float(self.cmd_x)
        twist_msg.linear.y = float(self.cmd_y)
        
        # publish the integrated ABSOLUTE altitude
        twist_msg.linear.z = float(self.target_z)
        
        twist_msg.angular.z = float(math.radians(self.cmd_yaw))
        
        self.cmd_vel_pub.publish(twist_msg)

def main(args=None):
    rclpy.init(args=args)
    node = JoystickTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
