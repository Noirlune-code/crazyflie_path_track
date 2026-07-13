# Crazyflie ROS 2 Autonomous Control Workspace

This is a comprehensive ROS 2 workspace for connecting to, controlling, and executing complex autonomous trajectories with a Crazyflie drone using Motive (OptiTrack) Motion Capture.

## 1. Prerequisites

### Hardware
*   **Drone:** Crazyflie 2.1 (or similar bitcraze drone).
*   **Radio:** Crazyradio PA dongle.
*   **Motion Capture:** OptiTrack system running Motive software.

### Software
*   **OS:** Ubuntu 22.04.
*   **ROS 2:** Humble.
*   **Dependencies:** Bitcraze `cflib` and `natnet` python libraries.

---

## 2. Motive MoCap Configuration

By default, the ROS nodes are configured to connect to Motive using **Unicast**.

### Using Unicast (Default)
In your Windows machine running Motive:
1. Open Motive and go to **View -> Data Streaming Pane**.
2. Check **Broadcast Frame Data**.
3. **Local Interface:** Select the correct IP address of the Motive machine (e.g., `10.61.61.108`).
4. **Transmission Type:** Select `Unicast`.

### Switching to Multicast
If you need to use Multicast (useful for multiple listener machines):
1. In Motive's Data Streaming Pane, change **Transmission Type** to `Multicast`.
2. In the source code of this workspace, you must update two files:
   - `src/cf_control/cf_control/mocap_receiver.py`
   - `src/cf_control/cf_control/rigidbody_publisher.py`
3. In both files, find the `NatNetClient` initialization and change `use_multicast=False` to `use_multicast=True`.

### Marker vs. Rigid Body Tracking
*   **Unlabeled Marker (Default Drone):** Currently, the drone is being detected by the system as an **unlabeled marker** (using `mocap_receiver.py`). 
*   **Changing to a Rigid Body:** To improve tracking reliability and get full 3D orientation (quaternions), it is highly recommended to attach 3 or more markers to your drone, select them in Motive, right-click, and select **Create Rigid Body**. 
*   **Publishing Rigid Bodies:** If you have rigid bodies defined in Motive (e.g., an obstacle, a wand, or a second drone), you can publish their pose data to ROS 2 topics. In a new terminal, run:
    ```bash
    ros2 run cf_control rigidbody_publisher
    ```
    This node automatically detects any active rigid bodies and publishes their Pose data to a topic matching their name (e.g., `/rigidbodies/drone_1`).

---

## 3. Installation & Building

1. **Clone the repository:**
   ```bash
   # Assuming you want to clone it into your home directory
   mkdir -p ~/crazyflie_ws
   cd ~/crazyflie_ws
   git clone <YOUR_GITHUB_REPO_URL> .
   ```

2. **Build the workspace:**
   ```bash
   cd ~/crazyflie_ws
   colcon build
   ```

3. **Source the workspace:**
   ```bash
   source install/setup.bash
   ```
   *(Tip: Add this line to your `~/.bashrc` to source it automatically in every new terminal).*

---

## 4. Configuration Parameters

The configuration files are located in `src/cf_control/config/`.

*   **`network_params.yaml`**: Ensure the `motive_server_ip`, `local_client_ip`, and `radio_uri` match your exact network and drone settings.
    ```yaml
    # Example:
    /drone_driver_node:
      ros__parameters:
        radio_uri: "radio://0/80/2M/E7E7E7E7E7"
    ```

---

## 5. Running the System

To launch the base flight nodes (which connects to MoCap and the Drone, and performs a basic takeoff hover):

```bash
ros2 launch cf_control base_flight.launch.py \
    network_params_file:=/path/to/your/crazyflie_ws/src/cf_control/config/network_params.yaml \
    takeoff_height:=0.5
```
*Note: You can point `network_params_file` to any custom YAML file if you have multiple drones/environments.*

---

## 6. Running Prebuilt Paths & Tools

This workspace comes with several prebuilt autonomous trajectories and utility scripts that you can run out-of-the-box. 

Once the base flight is running (Section 5) and the drone is hovering, open a new terminal, source the workspace (`source install/setup.bash`), and run any of the following:

### Landing the Drone
To safely land the drone at its current XY position:
```bash
ros2 run cf_control land_drone
```

### Prebuilt Geometric Paths
*   **Square Path:** `ros2 run cf_control square_generator`
*   **Circle Path:** `ros2 run cf_control circle_generator`
*   **Figure 8 Path:** `ros2 run cf_control figure8_generator`

### Rigid Body Follower
The `follower_node` allows the drone to automatically track and follow another rigid body tracked in Motive (e.g., a wand, a person's hand with markers, or another drone) while maintaining a constant spatial offset.

1. Ensure `rigidbody_publisher` is running (see Section 2).
2. Run the follower node, specifying the name of the rigid body and the desired offset (in meters):
```bash
ros2 run cf_control follower_node --ros-args -p target_name:=rigidbody1 -p offset_x:=0.0 -p offset_y:=0.0 -p offset_z:=0.5
```
*Note: The target name must match the name of the rigid body in Motive (spaces are converted to underscores and made lowercase, e.g., "Rigid Body 1" becomes "rigid_body_1").*

---

## 7. Writing and Executing Custom Paths

This repository is designed so you can easily write your own python scripts to command custom trajectories.

### Coordinate System
The system uses the standard ROS right-handed coordinate system based on the MoCap data:
*   **X:** Forward
*   **Y:** Left
*   **Z:** Up

### How to Write a Custom Path
Since the `resources` directory is ignored by git, you should keep your custom path scripts in a separate directory or create a new ROS 2 package for them.

Here is a minimal template for an autonomous python script interacting with this workspace:

```python
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class CustomTrajectoryNode(Node):
    def __init__(self):
        super().__init__('custom_trajectory')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        msg = Twist()
        # Move forward at 0.5 m/s
        msg.linear.x = 0.5 
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        self.cmd_vel_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CustomTrajectoryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### Running Your Custom Path
1. First, start the base flight launch file (as shown in Section 5) to connect to the drone and initiate hover.
2. In a new terminal (don't forget to `source install/setup.bash`), run your custom python script:
   ```bash
   python3 /path/to/your/custom_path.py
   ```
