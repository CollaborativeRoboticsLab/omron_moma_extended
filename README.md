# Omron MoMa extensions

Optional Velodyne VLP-16 and Orbbec Femto Bolt integrations for the Omron MoMa.

| Package | Purpose |
|---------|---------|
| `omron_moma_velodyne` | Simulated Velodyne lidar |
| `omron_moma_femtobolt` | Physical camera driver and simulated RGB-D camera |
| `omron_moma_simulation_extended` | Gripper simulation with both sensors and RViz |

## Combined simulation

With the MoMa simulation and sensor packages in the workspace, build and source
from the workspace root:

```bash
colcon build --packages-up-to omron_moma_simulation_extended
```

Choose a gripper simulation:

```bash
# OnRobot RG2
source install/setup.bash
ros2 launch omron_moma_simulation_extended simulation.launch.py \
  gripper_family:=onrobot gripper:=rg2 world:=grasp_test

# Custom soft two-finger gripper
source install/setup.bash
ros2 launch omron_moma_simulation_extended simulation.launch.py \
  gripper_family:=custom gripper:=soft_two_fingers world:=warehouse
```

- OnRobot grippers: `none`, `rg2`, `rg6`, `vgc10`. Custom: `none`, `soft_two_fingers`.
- Existing worlds: `empty`, `grasp_test`, `warehouse`.
- RViz and the Gazebo GUI start by default; disable them with `rviz:=false` and `gui:=false`.
- Controllers are disabled by default. Enable either `fixed_base_control:=true` or `mobile_base_control:=true`.
- The wrist camera is enabled by default for custom and OnRobot grippers. Set `gripper_camera:=false` to disable it; its color feed is `/wrist_camera/color/image_raw` and its depth feed is `/wrist_camera/depth/image_rect_raw`. Gripperless simulations have no wrist camera. The OnRobot simulation uses the custom gripper's spacer, camera mount, and D435 model; verify clearance and measure the actual mount.
- The OnRobot gripper defaults to a 90-degree wrist rotation. Set `mount_rpy` to override it. When the wrist camera is enabled, `mount_xyz` and `mount_rpy` are relative to the camera mount adapter rather than the flange.
- World, spawn, randomization, docking, and control options are forwarded. Run `ros2 launch omron_moma_simulation_extended simulation.launch.py --show-args` for all arguments.

Both sensors are mounted relative to `controlbox`. Set `velodyne_xyz`,
`velodyne_rpy`, `femtobolt_xyz`, and `femtobolt_rpy` to space-separated poses
in meters and radians. The default positions (`0.4 0 0.4` and `0.4 -0.15 0.4`)
are provisional; measure the actual mounts and check clearance and visibility.
Do not run physical drivers or standalone simulations with the same topic and
frame names simultaneously.

## Individual sensor simulations

```bash
colcon build --packages-select omron_moma_velodyne omron_moma_femtobolt
source install/setup.bash

# Launch one sensor simulation
ros2 launch omron_moma_velodyne simulation.launch.py
ros2 launch omron_moma_femtobolt simulation.launch.py
```

These standalone simulations use a static MoMa without arm or base controllers.
Both accept `world`, `gui`, `rviz`, `lidar`, and spawn pose arguments. To use
one sensor with a gripper simulation, pass its extension to the existing hook:

```bash
ros2 launch omron_moma_onrobot simulation.launch.py gripper:=rg2 \
	simulation_extension:=$(ros2 pkg prefix --share omron_moma_velodyne)/launch/velodyne.py

ros2 launch omron_moma_custom simulation.launch.py gripper:=soft_two_fingers \
	simulation_extension:=$(ros2 pkg prefix --share omron_moma_femtobolt)/launch/femtobolt.py
```

The hook accepts one extension at a time; use the combined simulation for both.
To open the camera RViz configuration separately:

```bash
rviz2 -d $(ros2 pkg prefix --share omron_moma_femtobolt)/config/femtobolt.rviz \
	--ros-args -p use_sim_time:=true
```

The simulated Velodyne publishes `/velodyne_points` in the `velodyne` frame. It
approximates VLP-16 geometry, not packets or device-specific fields. For a real
lidar, install `ros-$ROS_DISTRO-velodyne` and configure its driver and measured
mount transform; ensure only one publisher owns the frame.

The RGB-D simulation publishes color and depth images, camera info, and depth
points under `/femtobolt`. Images use optical frames; the Gazebo depth cloud uses
the forward-facing `femtobolt_depth_frame`. Its optics and body are approximate;
IR, time-of-flight artifacts, registration, and IMU behavior are not simulated.

## Physical Femto Bolt

Install the [Orbbec ROS 2 driver](https://github.com/CollaborativeRoboticsLab/OrbbecSDK_ROS2),
its dependencies, and the camera integration from the workspace root:

```bash
git clone https://github.com/CollaborativeRoboticsLab/OrbbecSDK_ROS2.git src/OrbbecSDK_ROS2
sudo apt install libgflags-dev libgoogle-glog-dev nlohmann-json3-dev \
  ros-$ROS_DISTRO-image-transport ros-$ROS_DISTRO-image-publisher \
  ros-$ROS_DISTRO-camera-info-manager ros-$ROS_DISTRO-diagnostic-updater \
  ros-$ROS_DISTRO-diagnostic-msgs
colcon build --packages-up-to omron_moma_femtobolt
source install/setup.bash
ros2 launch omron_moma_femtobolt camera.launch.py
```

Follow the driver instructions for host udev rules and pass the USB device into
the container. The default camera name is `femtobolt`, with color, depth, and IR
topics under `/femtobolt`. The driver supplies calibration and optical transforms.

Connect `femtobolt_link` to the robot using a measured transform in the robot
description, or enable the optional static transform:

```bash
ros2 launch omron_moma_femtobolt camera.launch.py publish_mount_tf:=true \
  parent_frame:=base_link mount_x:=0.0 mount_y:=0.0 mount_z:=0.0 \
  mount_roll:=0.0 mount_pitch:=0.0 mount_yaw:=0.0
```

Replace the example pose with measurements. Do not enable this transform if
another publisher provides it. Set `publish_tf:=false` when camera-internal
transforms are provided elsewhere.

For multiple cameras, use distinct `camera_name` values, select each with
`serial_number` or `usb_port`, and set `device_num` to the connected device
count. Camera stream and point-cloud options are forwarded to the driver. For
the perception vision driver, set `driver.vision.DefaultDriver.topic` to
`/femtobolt/color/image_raw` or the selected camera's color topic.