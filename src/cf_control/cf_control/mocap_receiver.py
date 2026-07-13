#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from natnet import DataFrame, NatNetClient
import threading
import time

class MocapReceiverNode(Node):
    def __init__(self):
        super().__init__('mocap_receiver_node')
        
        # Declare parameters
        self.declare_parameter('motive_server_ip', '10.61.61.108')
        self.declare_parameter('local_client_ip', '10.61.42.223')
        
        motive_server_ip = self.get_parameter('motive_server_ip').value
        local_client_ip = self.get_parameter('local_client_ip').value
        
        self.publisher_ = self.create_publisher(PoseStamped, '/mocap/pose', 10)
        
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
        
        # Run NatNet Client in a separate thread
        self.client_thread = threading.Thread(target=self.run_optitrack_stream, daemon=True)
        self.client_thread.start()
        
    def receive_new_frame(self, data_frame: DataFrame):
        if hasattr(data_frame, 'unlabeled_marker_pos') and data_frame.unlabeled_marker_pos:
            pos = data_frame.unlabeled_marker_pos[0]
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'mocap'
            msg.pose.position.x = -float(pos[0])
            msg.pose.position.y = -float(pos[1])
            msg.pose.position.z = float(pos[2])
            # Assuming rotation is not provided via unlabeled marker
            msg.pose.orientation.w = 1.0
            
            self.publisher_.publish(msg)

    def run_optitrack_stream(self):
        with self.streaming_client:
            self.streaming_client.request_modeldef()
            while rclpy.ok():
                time.sleep(0.01)
                try:
                    self.streaming_client.update_sync()
                except Exception as e:
                    pass

def main(args=None):
    rclpy.init(args=args)
    node = MocapReceiverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
