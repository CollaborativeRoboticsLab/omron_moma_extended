# Omron MoMa extensions

This repository holds optional MoMa additions, separate from the LD250 AMR and
standard MoMa sensor configurations. 

| Addition | Package | Description |
|----------|-------------|-------------|
| Velodyne VLP-16 | omron_moma_velodyne | Adds driver support and simulation for Velodyne VLP-16 lidar on the Omron MoMa platform |
| Orbbec Femto Bolt | omron_moma_femtobolt | Integrates the Orbbec ROS 2 camera driver with the Omron MoMa platform |

## Omron MoMa Velodyne

The `omron_moma_velodyne` package adds driver support for velodyne lidar on the 
Omron MoMa platform, along with simulation of a Velodyne VLP-16 lidar sensor with 
the Omron MoMa platform.

```bash
colcon build --packages-select omron_moma_velodyne
source install/setup.bash
ros2 launch omron_moma_velodyne simulation.launch.py
```

The standalone launch accepts `world`, `gui`, `lidar`, and spawn pose arguments.
RViz starts by default; pass `rviz:=false` to disable it.
`lidar` controls the standard LD250 scanners independently of the Velodyne.
The standalone model does not provide mobile-base or arm controllers.

To combine the sensor with a separately installed MoMa simulation package,
use its extension hook. For example:

```bash                         
ros2 launch omron_moma_onrobot simulation.launch.py gripper:=rg2 \
	simulation_extension:=$(ros2 pkg prefix --share omron_moma_velodyne)/launch/velodyne.py

ros2 launch omron_moma_custom simulation.launch.py gripper:=soft_two_fingers \
	simulation_extension:=$(ros2 pkg prefix --share omron_moma_velodyne)/launch/velodyne.py
```

The `velodyne` frame is fixed to the MoMa `controlbox` frame. `velodyne_xyz`
and `velodyne_rpy` are space-separated translation in meters and roll, pitch,
yaw in radians, respectively. Their default (`0.4 0 0.4`, `0 0 0`) is a
**provisional** position in front of the arm; measure and update it for the
actual bracket, ensuring that the sensor has adequate clearance and visibility.

The simulated cloud is published on `/velodyne_points` with frame `velodyne`.
It approximates VLP-16 geometry and does not simulate Velodyne packets or
device-specific point fields such as ring and per-point time. It does not
configure the physical lidar or publish a hardware transform. When installing
the device, add the measured fixed transform and configure its driver in this
extension, ensuring that only one publisher owns the `velodyne` TF frame.

## Omron MoMa Femto Bolt

The `omron_moma_femtobolt` package wraps the
[Orbbec ROS 2 driver](https://github.com/CollaborativeRoboticsLab/OrbbecSDK_ROS2).
It is independent of the gripper and Velodyne packages. To install the driver
and build the integration in this workspace:

```bash
git clone https://github.com/CollaborativeRoboticsLab/OrbbecSDK_ROS2.git src/OrbbecSDK_ROS2
sudo apt install libgflags-dev libgoogle-glog-dev nlohmann-json3-dev \
	ros-jazzy-image-transport ros-jazzy-image-publisher ros-jazzy-camera-info-manager \
	ros-jazzy-diagnostic-updater ros-jazzy-diagnostic-msgs
colcon build --packages-up-to omron_moma_femtobolt
source install/setup.bash
ros2 launch omron_moma_femtobolt camera.launch.py
```

The camera must be accessible over USB. Follow the driver's installation
instructions for its udev rules on the host and pass the USB device through to
the container. The default name `femtobolt` publishes, among other topics:

- `/femtobolt/color/image_raw` and `/femtobolt/color/camera_info`
- `/femtobolt/depth/image_raw`, `/femtobolt/depth/camera_info`, and `/femtobolt/depth/points`
- `/femtobolt/ir/image_raw` and `/femtobolt/ir/camera_info`

The driver supplies the camera calibration and optical-frame transforms. To
connect its `femtobolt_link` to the robot, use a measured mounting transform
in the robot description or opt in to this package's static transform:

```bash
ros2 launch omron_moma_femtobolt camera.launch.py publish_mount_tf:=true \
	parent_frame:=base_link mount_x:=0.0 mount_y:=0.0 mount_z:=0.0 \
	mount_roll:=0.0 mount_pitch:=0.0 mount_yaw:=0.0
```

Replace the example translation in meters and roll, pitch, and yaw in radians
with the measured pose of the driver camera-link frame relative to the parent.
The transform is disabled by default; do not enable it when another node or
robot description already publishes that camera link. `publish_tf:=false`
disables the driver's camera-internal transforms when they are supplied elsewhere.

For multiple cameras, launch one instance per device with distinct
`camera_name` values, select each using `serial_number` or `usb_port`, and set
`device_num` to the number of connected devices. Color, depth, IR, point-cloud,
colored-point-cloud, and depth-registration options can be set using the
corresponding driver launch arguments. For the existing perception vision
driver, set `driver.vision.DefaultDriver.topic` to
`/femtobolt/color/image_raw`, or to the chosen camera's color topic.

This package currently integrates physical cameras; it does not yet provide a
Femto Bolt simulation model.