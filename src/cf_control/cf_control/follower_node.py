#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import time
import math

class FollowerNode(Node):
    def __init__(self):
        super().__init__('follower_node')
        
        self.declare_parameter('target_name', 'rigidbody1')
        self.declare_parameter('offset_x', 0.0)
        self.declare_parameter('offset_y', 0.0)
        self.declare_parameter('offset_z', 0.5)
        self.declare_parameter('max_velocity', 0.3)
        self.declare_parameter('target_timeout', 1.0)
        self.declare_parameter('arrival_threshold', 0.1)
        
        target_name = str(self.get_parameter('target_name').value).replace(" ", "_").lower()
        self.offset_x = self.get_parameter('offset_x').value
        self.offset_y = self.get_parameter('offset_y').value
        self.offset_z = self.get_parameter('offset_z').value
        self.max_velocity = self.get_parameter('max_velocity').value
        self.target_timeout = self.get_parameter('target_timeout').value
        self.arrival_threshold = self.get_parameter('arrival_threshold').value
        
        self.publisher_ = self.create_publisher(PoseStamped, '/cmd_pos', 10)
        self.mocap_sub = self.create_subscription(PoseStamped, '/mocap/pose', self.mocap_cb, 10)
        self.rb_sub = self.create_subscription(PoseStamped, f'/rigidbodies/{target_name}', self.rb_cb, 10)
        
        self.current_pose = None
        self.rb_pose = None
        self.last_rb_time = 0.0
        
        self.phase = 1 # 1: Spatial Acquisition, 2: Yaw Mimicking
        self.initial_yaw_captured = False
        self.drone_yaw = 0.0
        self.virtual_pos = None
        
        self.get_logger().info(f"Follower Initialized. Waiting for Target: '{target_name}'...")
        
        # Start control loop at 50Hz
        self.timer = self.create_timer(0.02, self.control_loop)
        
    def mocap_cb(self, msg: PoseStamped):
        self.current_pose = msg.pose.position
        
    def rb_cb(self, msg: PoseStamped):
        self.rb_pose = msg.pose
        self.last_rb_time = time.time()
        
    def get_yaw_from_quat(self, q):
        # Extract yaw from quaternion
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)
        
    def control_loop(self):
        if not self.current_pose or not self.rb_pose:
            return
            
        # Check timeout
        if time.time() - self.last_rb_time > self.target_timeout:
            self.get_logger().error(f"Lost Rigid Body for {self.target_timeout}s! Terminating follower.")
            rclpy.shutdown()
            return
            
        # Target spatial coordinates
        target_x = self.rb_pose.position.x + self.offset_x
        target_y = self.rb_pose.position.y + self.offset_y
        target_z = self.rb_pose.position.z + self.offset_z
        
        # Current spatial coordinates
        curr_x = self.current_pose.x
        curr_y = self.current_pose.y
        curr_z = self.current_pose.z
        
        # Initialize virtual setpoint to current drone position on first tick
        if self.virtual_pos is None:
            self.virtual_pos = [curr_x, curr_y, curr_z]
            
        # Calculate error from virtual setpoint, NOT physical drone position
        err_x = target_x - self.virtual_pos[0]
        err_y = target_y - self.virtual_pos[1]
        err_z = target_z - self.virtual_pos[2]
        
        dist = math.sqrt(err_x**2 + err_y**2 + err_z**2)
        
        # Velocity clamp (max step per tick)
        dt = 0.02 # 50Hz
        max_step = self.max_velocity * dt
        
        if dist > max_step:
            scale = max_step / dist
            step_x = err_x * scale
            step_y = err_y * scale
            step_z = err_z * scale
        else:
            step_x = err_x
            step_y = err_y
            step_z = err_z
            
        # Update virtual setpoint
        self.virtual_pos[0] += step_x
        self.virtual_pos[1] += step_y
        self.virtual_pos[2] += step_z
        
        cmd_x = self.virtual_pos[0]
        cmd_y = self.virtual_pos[1]
        cmd_z = self.virtual_pos[2]
        
        # Determine Phase & Yaw
        if self.phase == 1:
            if not self.initial_yaw_captured:
                # Capture drone's starting yaw so it stays perfectly still
                self.drone_yaw = 0.0 # Standard forward
                self.initial_yaw_captured = True
                
            if dist < self.arrival_threshold:
                self.get_logger().info("Arrival Threshold Reached. Entering Phase 2: Yaw Mimicking!")
                self.phase = 2
                
        if self.phase == 2:
            # Mimic Rigid Body Yaw
            self.drone_yaw = self.get_yaw_from_quat(self.rb_pose.orientation)

        # Note: We send yaw as 'w' in quaternion for our driver to pick up, or we can use w just as a container.
        # drone_driver expects yaw to be handled. In cmd_pos_cb of drone_driver: "Assuming yaw is sent in w for now, or just 0".
        # Let's pack yaw into w.
        
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = cmd_x
        msg.pose.position.y = cmd_y
        msg.pose.position.z = cmd_z
        
        # Pack yaw in w (matching drone_driver convention, though we need to patch drone_driver to read it)
        msg.pose.orientation.w = self.drone_yaw
        
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = FollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
