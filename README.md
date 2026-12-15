# Omron MoMa extensions

This repository holds optional MoMa additions, separate from the LD250 AMR and
standard MoMa sensor configurations. 

| Addition | Package | Description |
|----------|-------------|-------------|
| Velodyne VLP-16 | omron_moma_velodyne | Adds driver support and simulation for Velodyne VLP-16 lidar on the Omron MoMa platform |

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