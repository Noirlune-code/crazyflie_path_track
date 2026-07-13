#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from natnet import DataFrame, NatNetClient
import threading
import time

class RigidBodyPublisherNode(Node):
    def __init__(self):
        super().__init__('rigidbody_publisher_node')
        
        self.declare_parameter('motive_server_ip', '10.61.61.108')
        self.declare_parameter('local_client_ip', '10.61.42.223')
        
        motive_server_ip = self.get_parameter('motive_server_ip').value
        local_client_ip = self.get_parameter('local_client_ip').value
        
        # Dictionary to store dynamically created publishers
        self.publishers_dict = {}
        self.frame_count = 0
        
        self.get_logger().info(f"Connecting to NatNet server {motive_server_ip} from {local_client_ip}...")
        
        # ---------------------------------------------------------
        # MOTIVE MOCAP CONFIGURATION (UNICAST VS MULTICAST)
        # ---------------------------------------------------------
        # This node currently uses UNICAST mode (use_multicast=False).
        # To use Unicast, in Motive go to View -> Data Streaming Pane:
        #   - Broadcast Frame Data: True
        #   - Local Interface: Select the correct Motive IP
        #   - Transmission Type: Unicast
        #
        # To use MULTICAST mode:
        #   1. In Motive, set Transmission Type to Multicast.
        #   2. Change `use_multicast=True` below.
        # ---------------------------------------------------------
        self.streaming_client = NatNetClient(
            server_ip_address=motive_server_ip, 
            local_ip_address=local_client_ip, 
            use_multicast=False
        )
        self.streaming_client.on_data_frame_received_event.handlers.append(self.receive_new_frame)
        
        self.client_thread = threading.Thread(target=self.run_optitrack_stream, daemon=True)
        self.client_thread.start()
        
    def receive_new_frame(self, data_frame: DataFrame):
        try:
            self.frame_count += 1
            if self.frame_count % 100 == 0:
                self.get_logger().info(f"Received 100 frames. rigid_bodies present: {hasattr(data_frame, 'rigid_bodies')}")
                if hasattr(data_frame, 'rigid_bodies'):
                    self.get_logger().info(f"Number of rigid bodies in frame: {len(data_frame.rigid_bodies)}")
            
            if hasattr(data_frame, 'rigid_bodies') and data_frame.rigid_bodies:
                for rb in data_frame.rigid_bodies:
                    # Fallback to ID if name is not present
                    name = ""
                    if hasattr(rb, 'name') and rb.name:
                        name = str(rb.name).replace(" ", "_").lower()
                    else:
                        name = f"rb_{getattr(rb, 'id_num', 'unknown')}"
                        
                    topic_name = f'/rigidbodies/{name}'
                    
                    if topic_name not in self.publishers_dict:
                        self.publishers_dict[topic_name] = self.create_publisher(PoseStamped, topic_name, 10)
                        self.get_logger().info(f"Discovered new Rigid Body: '{name}'. Publishing to {topic_name}")
                    
                    msg = PoseStamped()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = 'mocap'
                    
                    msg.pose.position.x = -float(rb.pos[0])
                    msg.pose.position.y = -float(rb.pos[1])
                    msg.pose.position.z = float(rb.pos[2])
                    
                    msg.pose.orientation.x = float(rb.rot[0])
                    msg.pose.orientation.y = float(rb.rot[1])
                    msg.pose.orientation.z = float(rb.rot[2])
                    msg.pose.orientation.w = float(rb.rot[3])
                    
                    self.publishers_dict[topic_name].publish(msg)
        except Exception as e:
            self.get_logger().error(f"Error in receive_new_frame: {str(e)}")

    def run_optitrack_stream(self):
        with self.streaming_client:
            self.streaming_client.request_modeldef()
            while rclpy.ok():
                time.sleep(0.01)
                try:
                    self.streaming_client.update_sync()
                except Exception:
                    pass

def main(args=None):
    rclpy.init(args=args)
    node = RigidBodyPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
