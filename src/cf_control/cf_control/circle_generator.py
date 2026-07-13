#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import time
import math

class CircleGeneratorNode(Node):
    def __init__(self):
        super().__init__('circle_generator_node')
        
        self.declare_parameter('radius', 0.4)
        self.declare_parameter('sweep_duration', 15.0)
        self.declare_parameter('velocity', 0.2)
        self.declare_parameter('hover_time', 1.0)
        self.declare_parameter('roll', 0.0)
        self.declare_parameter('pitch', 0.0)
        self.declare_parameter('yaw', 0.0)
        
        self.radius = self.get_parameter('radius').value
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
        
        self.get_logger().info("Circle Generator Initialized. Waiting for Moccap data...")
        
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

    def generate_min_jerk_trajectory(self, start, target, v_max):
        dist = ((target[0] - start[0])**2 + (target[1] - start[1])**2 + (target[2] - start[2])**2)**0.5
        duration = max(1.0, 2.0 * dist / v_max) if dist > 0 else 1.0
        
        hz = 50.0
        start_time = time.time()
        
        while rclpy.ok() and (time.time() - start_time) < duration:
            t = time.time() - start_time
            tau = t / duration
            s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
            
            x = start[0] + (target[0] - start[0]) * s
            y = start[1] + (target[1] - start[1]) * s
            z = start[2] + (target[2] - start[2]) * s
            
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = x
            msg.pose.position.y = y
            msg.pose.position.z = z
            msg.pose.orientation.w = 1.0
            
            self.publisher_.publish(msg)
            time.sleep(1.0 / hz)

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
        
        # Calculate rotated edge
        base_edge = (self.radius, 0.0, 0.0)
        rx, ry, rz = self.apply_rotation(*base_edge)
        edge_pos = (center[0] + rx, center[1] + ry, center[2] + rz)
        
        # 1. Move to Edge
        self.get_logger().info(f"Moving to Edge: {edge_pos}")
        self.generate_min_jerk_trajectory(center, edge_pos, self.velocity)
        self.active_hover(edge_pos, self.hover_time)
        
        # 2. Sweep Circle
        self.get_logger().info(f"Initiating {self.sweep_duration}-second circular sweep")
        hz = 50.0
        sweep_start = time.time()
        
        while rclpy.ok():
            t = time.time() - sweep_start
            if t >= self.sweep_duration:
                break
            
            angle = (2 * math.pi * t) / self.sweep_duration
            
            base_x = self.radius * math.cos(angle)
            base_y = self.radius * math.sin(angle)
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
            
        self.active_hover(edge_pos, self.hover_time)
            
        # 3. Return to Center
        self.get_logger().info(f"Returning to Center: {center}")
        self.generate_min_jerk_trajectory(edge_pos, center, self.velocity)
        self.active_hover(center, self.hover_time)
        
        self.get_logger().info("Circle traversal complete. Terminating node to return to driver hover.")
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = CircleGeneratorNode()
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
