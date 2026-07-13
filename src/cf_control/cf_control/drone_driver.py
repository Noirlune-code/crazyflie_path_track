#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Empty
from rclpy.qos import QoSProfile, DurabilityPolicy
import threading
import time
import math

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig

class DroneDriverNode(Node):
    def __init__(self):
        super().__init__('drone_driver_node')
        
        self.declare_parameter('radio_uri', 'radio://0/80/2M/E7E7E7E7E7')
        self.declare_parameter('takeoff_height', 0.5)
        
        self.uri = self.get_parameter('radio_uri').value
        self.takeoff_height = self.get_parameter('takeoff_height').value
        
        self.current_pose = None
        self.is_fresh_mocap = False
        self.z_offset = 0.0
        
        self.ekf_x, self.ekf_y, self.ekf_z = 0.0, 0.0, 0.0
        self.is_calibrating_ekf = False
        self.ekf_calibration_data = []
        
        self.last_cmd_time = 0.0
        self.last_mocap_time = 0.0
        self.hover_target = None
        
        # State Tracking
        self.state = 'INIT' # INIT -> EKF_CONVERGE -> TAKEOFF -> HOVER/CMD
        
        self.mocap_sub = self.create_subscription(PoseStamped, '/mocap/pose', self.mocap_cb, 10)
        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.cmd_pos_sub = self.create_subscription(PoseStamped, '/cmd_pos', self.cmd_pos_cb, 10)
        self.cmd_stop_sub = self.create_subscription(Empty, '/cmd_stop', self.cmd_stop_cb, 10)
        
        latch_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.home_pose_pub = self.create_publisher(PoseStamped, '/home_pose', latch_qos) # Latched-like usage
        
        self.scf = None
        self.cf = None
        
        # Control thread
        self.flight_thread = threading.Thread(target=self.flight_loop, daemon=True)
        self.flight_thread.start()
        
    def mocap_cb(self, msg: PoseStamped):
        self.current_pose = {
            'x': msg.pose.position.x,
            'y': msg.pose.position.y,
            'z': msg.pose.position.z
        }
        self.is_fresh_mocap = True
        self.last_mocap_time = time.time()
        
    def cmd_vel_cb(self, msg: Twist):
        self.last_cmd_time = time.time()
        self.hover_target = None
        if self.state == 'ACTIVE' and self.cf:
            self.cf.commander.send_hover_setpoint(
                msg.linear.x,
                msg.linear.y,
                math.degrees(msg.angular.z),
                msg.linear.z
            )
            
    def cmd_pos_cb(self, msg: PoseStamped):
        self.last_cmd_time = time.time()
        self.hover_target = None
        if self.state == 'ACTIVE' and self.cf:
            # We pack yaw into the 'w' field of orientation (in radians)
            yaw_deg = math.degrees(msg.pose.orientation.w)
            self.cf.commander.send_position_setpoint(
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z,
                yaw_deg
            )

    def cmd_stop_cb(self, msg: Empty):
        self.get_logger().warn("RECEIVED /cmd_stop! Cutting motors.")
        self.state = 'LANDED'
        if self.cf:
            self.cf.commander.send_stop_setpoint()


    def cb_kinematics(self, timestamp, data, logconf):
        self.ekf_x = data['stateEstimate.x']
        self.ekf_y = data['stateEstimate.y']
        self.ekf_z = data['stateEstimate.z']
        
        if self.is_calibrating_ekf:
            self.ekf_calibration_data.append((
                self.ekf_x, self.ekf_y, self.ekf_z
            ))

    def extpos_sender_loop(self):
        target_period = 1.0 / 75.0 
        while rclpy.ok() and self.scf:
            loop_start = time.time()
            if self.current_pose is not None and self.is_fresh_mocap:
                cf_x = self.current_pose['x']           
                cf_y = self.current_pose['y']         
                cf_z = self.current_pose['z'] - self.z_offset 
                self.cf.extpos.send_extpos(cf_x, cf_y, cf_z)
                self.is_fresh_mocap = False 
            
            # Fail-safe Logic for Mocap
            if time.time() - self.last_mocap_time > 1.0:
                self.get_logger().error("Mocap heartbeat failed! Triggering emergency landing.")
                self.cf.commander.send_stop_setpoint()
                
            elapsed = time.time() - loop_start
            time.sleep(max(0.0, target_period - elapsed))

    def flight_loop(self):
        self.get_logger().info("1. Waiting for OptiTrack /mocap/pose data...")
        while self.current_pose is None and rclpy.ok():
            time.sleep(1.0)
            
        self.z_offset = self.current_pose['z'] - 0.02
        self.get_logger().info(f"Tracking Confirmed! Z-Offset: {self.z_offset:.3f}m")
        
        self.get_logger().info("2. Booting Radio Drivers...")
        cflib.crtp.init_drivers()
        
        self.get_logger().info(f"3. Establishing Link to Crazyflie at {self.uri}...")
        try:
            with SyncCrazyflie(self.uri, cf=Crazyflie(rw_cache='./cache')) as scf:
                self.scf = scf
                self.cf = scf.cf
                
                # Setup Log for EKF Sampling
                log_kinematics = LogConfig(name='Kinematics', period_in_ms=10)
                log_kinematics.add_variable('stateEstimate.x', 'float')
                log_kinematics.add_variable('stateEstimate.y', 'float')
                log_kinematics.add_variable('stateEstimate.z', 'float')
                scf.cf.log.add_config(log_kinematics)
                log_kinematics.data_received_cb.add_callback(self.cb_kinematics)
                log_kinematics.start()
                
                # EKF Setup
                self.cf.param.set_value('stabilizer.estimator', '2')
                self.cf.param.set_value('locSrv.extPosStdDev', '0.01')
                
                mocap_init_x = self.current_pose['x']
                mocap_init_y = self.current_pose['y']
                mocap_init_z = self.current_pose['z'] - self.z_offset
                
                self.cf.param.set_value('kalman.initialX', f"{mocap_init_x:.4f}")
                self.cf.param.set_value('kalman.initialY', f"{mocap_init_y:.4f}")
                self.cf.param.set_value('kalman.initialZ', f"{mocap_init_z:.4f}")
                
                self.cf.param.set_value('kalman.resetEstimation', '1')
                time.sleep(0.1) 
                self.cf.param.set_value('kalman.resetEstimation', '0')
                
                self.get_logger().info("Waiting for EKF to stabilize (2 seconds)...")
                time.sleep(2.0) 
                
                threading.Thread(target=self.extpos_sender_loop, daemon=True).start()
                
                self.get_logger().info("Sampling EKF data for origin confidence (4 seconds)...")
                self.is_calibrating_ekf = True
                time.sleep(4.0)
                self.is_calibrating_ekf = False
                
                if not self.ekf_calibration_data:
                    self.get_logger().warn("No EKF data sampled! Using Mocap Initial.")
                    self.home_x, self.home_y, self.home_z = mocap_init_x, mocap_init_y, mocap_init_z
                else:
                    x_vals = [d[0] for d in self.ekf_calibration_data]
                    y_vals = [d[1] for d in self.ekf_calibration_data]
                    z_vals = [d[2] for d in self.ekf_calibration_data]
                    self.home_x = sum(x_vals) / len(x_vals)
                    self.home_y = sum(y_vals) / len(y_vals)
                    self.home_z = sum(z_vals) / len(z_vals)
                    self.get_logger().info(f"EKF Origin Locked: X={self.home_x:.3f}, Y={self.home_y:.3f}, Z={self.home_z:.3f}")
                
                # Publish home pose
                home_msg = PoseStamped()
                home_msg.header.stamp = self.get_clock().now().to_msg()
                home_msg.header.frame_id = 'mocap'
                home_msg.pose.position.x = self.home_x
                home_msg.pose.position.y = self.home_y
                home_msg.pose.position.z = self.home_z
                self.home_pose_pub.publish(home_msg)

                # Takeoff sequence
                self.get_logger().info(">>> FLIGHT SEQUENCE ARMED - READY FOR TAKEOFF <<<")
                self.get_logger().info(">>> Press [ENTER] in this terminal to execute automated takeoff... <<<")
                try:
                    with open('/dev/tty', 'r') as tty:
                        tty.readline()
                except Exception:
                    input() # Fallback
                
                # Takeoff using linear trajectory logic
                ground_pos = (self.home_x, self.home_y, self.home_z)
                target_pos = (self.home_x, self.home_y, self.home_z + self.takeoff_height)
                self.execute_linear_trajectory(scf, ground_pos, target_pos, hz=50)
                
                self.get_logger().info("Stable Hover Reached. Switching to ACTIVE mode.")
                self.state = 'ACTIVE'
                self.last_cmd_time = time.time()
                
                # Hover and Command loop
                while rclpy.ok():
                    if self.state == 'LANDED':
                        self.get_logger().info("Flight loop exited due to LANDED state.")
                        break
                        
                    if time.time() - self.last_cmd_time > 0.5:
                        if self.hover_target is None:
                            self.hover_target = (self.ekf_x, self.ekf_y, self.ekf_z)
                            self.get_logger().info(f"Signal lost. Latching hover at Z={self.hover_target[2]:.2f}m")
                            
                        # Override incoming modes and lock into stationary hover
                        self.cf.commander.send_position_setpoint(
                            self.hover_target[0], self.hover_target[1], self.hover_target[2], 0.0
                        )
                    time.sleep(0.02) # 50Hz control loop
                    
        except KeyboardInterrupt:
            self.get_logger().warn("EMERGENCY KILL SWITCH (KeyboardInterrupt)")
            if self.cf:
                self.cf.commander.send_stop_setpoint()
        except Exception as e:
            self.get_logger().error(f"Flight loop exception: {e}")
            if self.cf:
                self.cf.commander.send_stop_setpoint()

    def execute_linear_trajectory(self, scf, start, target, hz):
        # Simplified MinJerk logic
        duration = max(1.0, 2.0 * abs(target[2] - start[2]) / 0.2) # Assuming 0.2 m/s vel_z for safe takeoff
        c0 = start[2]
        c3 = 10 * (target[2] - start[2]) / duration**3
        c4 = -15 * (target[2] - start[2]) / duration**4
        c5 = 6 * (target[2] - start[2]) / duration**5
        
        start_time = time.time()
        while time.time() - start_time < duration:
            t = time.time() - start_time
            z = c0 + c3*t**3 + c4*t**4 + c5*t**5
            scf.cf.commander.send_position_setpoint(target[0], target[1], z, 0.0)
            time.sleep(1.0 / hz)

def main(args=None):
    rclpy.init(args=args)
    node = DroneDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
