#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty
import time
import argparse
import sys

from rclpy.qos import QoSProfile, DurabilityPolicy

class LandDroneNode(Node):
    def __init__(self, mode):
        super().__init__('land_drone_node')
        
        self.mode = mode
        
        self.declare_parameter('land_velocity', 0.1)
        self.declare_parameter('rtl_altitude', 0.6)
        
        self.land_velocity = self.get_parameter('land_velocity').value
        self.rtl_altitude = self.get_parameter('rtl_altitude').value
        
        self.cmd_pos_pub = self.create_publisher(PoseStamped, '/cmd_pos', 10)
        self.cmd_stop_pub = self.create_publisher(Empty, '/cmd_stop', 10)
        
        self.mocap_sub = self.create_subscription(PoseStamped, '/mocap/pose', self.mocap_cb, 10)
        
        latch_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.home_pose_sub = self.create_subscription(PoseStamped, '/home_pose', self.home_pose_cb, latch_qos)
        
        self.current_pose = None
        self.home_pose = None
        
        self.get_logger().info(f"Landing script initialized in mode: {self.mode}")
        
        # Start landing sequence
        import threading
        threading.Thread(target=self.execute_landing, daemon=True).start()

    def mocap_cb(self, msg: PoseStamped):
        self.current_pose = msg.pose.position

    def home_pose_cb(self, msg: PoseStamped):
        self.home_pose = msg.pose.position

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
            
            self.cmd_pos_pub.publish(msg)
            time.sleep(1.0 / hz)

    def execute_landing(self):
        # Wait for current pose
        self.get_logger().info("Waiting for current pose...")
        while self.current_pose is None and rclpy.ok():
            time.sleep(0.1)
            
        start = (self.current_pose.x, self.current_pose.y, self.current_pose.z)
        
        if self.mode == 'rtl':
            self.get_logger().info("Waiting for home pose (RTL)...")
            while self.home_pose is None and rclpy.ok():
                time.sleep(0.1)
                
            # Phase 1: Ascend/Descend to RTL Altitude
            self.get_logger().info(f"Adjusting altitude to RTL safe altitude: {self.rtl_altitude}m")
            transit_start = start
            transit_alt = (start[0], start[1], self.rtl_altitude)
            self.generate_min_jerk_trajectory(transit_start, transit_alt, 0.2)
            time.sleep(0.5)
            
            # Phase 2: Horizontal transit to home (X, Y)
            self.get_logger().info(f"Transiting horizontally to home (X={self.home_pose.x:.2f}, Y={self.home_pose.y:.2f})")
            transit_xy = (self.home_pose.x, self.home_pose.y, self.rtl_altitude)
            self.generate_min_jerk_trajectory(transit_alt, transit_xy, 0.3)
            time.sleep(0.5)
            
            # Start descent from here
            start = transit_xy
            
        # Common Phase: Vertical Descent
        self.get_logger().info("Executing vertical descent...")
        target = (start[0], start[1], 0.05) # Target slightly above ground to prevent slamming
        self.generate_min_jerk_trajectory(start, target, self.land_velocity)
        
        # Hover very briefly
        time.sleep(0.5)
        
        # Send STOP
        self.get_logger().warn("Touchdown! Cutting motors.")
        msg = Empty()
        self.cmd_stop_pub.publish(msg)
        
        time.sleep(1.0) # Give it time to publish
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description="Crazyflie Landing Script")
    parser.add_argument('--mode', type=str, choices=['land_now', 'rtl'], default='land_now',
                        help="Landing mode: 'land_now' descends in place, 'rtl' returns to EKF origin.")
    
    # ROS 2 argument parsing hack to separate standard args from ROS args
    args, ros_args = parser.parse_known_args(sys.argv)
    
    rclpy.init(args=ros_args)
    node = LandDroneNode(mode=args.mode)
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
