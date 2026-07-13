#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import time
import math

class Figure8GeneratorNode(Node):
    def __init__(self):
        super().__init__('figure8_generator_node')
        
        self.declare_parameter('scale_a', 0.6)
        self.declare_parameter('sweep_duration', 20.0)
        self.declare_parameter('velocity', 0.2)
        self.declare_parameter('hover_time', 1.0)
        self.declare_parameter('roll', 0.0)
        self.declare_parameter('pitch', 0.0)
        self.declare_parameter('yaw', 0.0)
        
        self.scale_a = self.get_parameter('scale_a').value
        self.sweep_duration = self.get_parameter('sweep_duration').value
        self.velocity = self.get_parameter('velocity').value
        self.hover_time = self.get_parameter('hover_time').value
        self.roll = math.radians(self.get_parameter('roll').value)
        self.pitch = math.radians(self.get_parameter('pitch').value)
        self.yaw = math.radians(self.get_parameter('yaw').value)
        
        self.publisher_ = self.create_publisher(PoseStamped, '/cmd_pos', 10)
        self.mocap_sub = self.create_subscription(PoseStamped, '/mocap/pose', self.mocap_cb, 10)
        
        self.current_pose = None
        self.start_pose = None
        self.running = False
        
        self.get_logger().info("Figure-8 Generator Initialized. Waiting for Moccap data...")
        
    def mocap_cb(self, msg: PoseStamped):
        self.current_pose = msg.pose.position
        
        if not self.running and self.current_pose:
            self.running = True
            self.start_pose = self.current_pose
            self.get_logger().info("Captured current position. Starting sequence...")
            import threading
            threading.Thread(target=self.execute_sequence, daemon=True).start()

    def apply_rotation(self, x, y, z):
        # Apply standard XYZ Euler Rotation Matrix
        r, p, y_yaw = self.roll, self.pitch, self.yaw
        
        x_rot = (x * math.cos(p) * math.cos(y_yaw) + 
                 y * (math.sin(r) * math.sin(p) * math.cos(y_yaw) - math.cos(r) * math.sin(y_yaw)) + 
                 z * (math.cos(r) * math.sin(p) * math.cos(y_yaw) + math.sin(r) * math.sin(y_yaw)))
                 
        y_rot = (x * math.cos(p) * math.sin(y_yaw) + 
                 y * (math.sin(r) * math.sin(p) * math.sin(y_yaw) + math.cos(r) * math.cos(y_yaw)) + 
                 z * (math.cos(r) * math.sin(p) * math.sin(y_yaw) - math.sin(r) * math.cos(y_yaw)))
                 
        z_rot = (-x * math.sin(p) + 
                 y * math.sin(r) * math.cos(p) + 
                 z * math.cos(r) * math.cos(p))
                 
        return (x_rot, y_rot, z_rot)

    def active_hover(self, target, duration):
        hz = 50.0
        start_time = time.time()
        while rclpy.ok() and (time.time() - start_time) < duration:
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = target[0]
            msg.pose.position.y = target[1]
            msg.pose.position.z = target[2]
            msg.pose.orientation.w = 1.0
            self.publisher_.publish(msg)
            time.sleep(1.0 / hz)

    def execute_sequence(self):
        center = (self.start_pose.x, self.start_pose.y, self.start_pose.z)
        
        # 1. Active hover at center to stabilize
        self.get_logger().info(f"Hovering at center to start: {center}")
        self.active_hover(center, self.hover_time)
        
        # 2. Sweep Lemniscate of Gerono
        self.get_logger().info(f"Initiating {self.sweep_duration}-second Figure-8 sweep (Lemniscate)")
        hz = 50.0
        sweep_start = time.time()
        
        while rclpy.ok():
            t = time.time() - sweep_start
            if t >= self.sweep_duration:
                break
            
            # Parametric variable theta sweeps from 0 to 2PI
            theta = (2 * math.pi * t) / self.sweep_duration
            
            # Base Lemniscate of Gerono (flat)
            base_x = self.scale_a * math.sin(theta)
            base_y = self.scale_a * math.sin(theta) * math.cos(theta)
            base_z = 0.0
            
            rx, ry, rz = self.apply_rotation(base_x, base_y, base_z)
            
            target_x = center[0] + rx
            target_y = center[1] + ry
            target_z = center[2] + rz
            
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = target_x
            msg.pose.position.y = target_y
            msg.pose.position.z = target_z
            msg.pose.orientation.w = 1.0
            self.publisher_.publish(msg)
            
            time.sleep(1.0 / hz)
            
        # 3. Return to Center
        self.get_logger().info(f"Figure-8 complete. Hovering at center: {center}")
        self.active_hover(center, self.hover_time)
        
        self.get_logger().info("Figure-8 traversal complete. Terminating node to return to driver hover.")
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = Figure8GeneratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
