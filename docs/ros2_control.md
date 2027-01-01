# ros2_control

A variant with a `cad/ros2_control.json` has a `<ros2_control>` block in its xacro: `lite_dummy`, `lite_bimanual`, `lite_biped` and `lite_biped_alpha`. `lite` and `lite_pro` have a model-only xacro.

## Backends

Two xacro args select the backend, as in the [Universal Robots description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/ros2/urdf/ur.ros2_control.xacro):

| `sim_mujoco` | `use_mock_hardware` | Backend |
|---|---|---|
| `false` | `false` | `humanoid_devices_robstride/RobstrideSystem` |
| `false` | `true` | `mock_components/GenericSystem` |
| `true` | any | `mujoco_ros2_control/MujocoSystem` |

Each backend has one `<ros2_control>` block for each CAN bus, with the same component names. The joint macros always write their hardware params, because each backend ignores the params that it does not know. These parts differ between the backends:

- Mock hardware declares the `safety_level` and `safety_flags` gpio state interfaces of each block. `RobstrideSystem` exports these interfaces itself, and `MujocoSystem` does not have them.
- Only the real backend gets the `can_interface` and `calibration_file` hardware params.
- Only MuJoCo and the real backend have the base IMU block of the bipeds.

`sim_mujoco` is not related to the `use_sim_time` node parameter, which controls the clock.

## Actuator parameters

`RobstrideSystem` can write these optional values of `cad/ros2_control.json` to the actuators at each activation. It reads each value back and does not enable the actuators of that CAN bus if one of them is different.

- `firmware_gains`: the current-loop gains and the velocity filter gain of each actuator model.
- `"hardware_params": {"write_firmware_limits": "true"}`: also writes the `torque_limit` and the `current_limit` of each joint.

`lite_bimanual`, `lite_biped` and `lite_biped_alpha` set them. The actuators of `lite_dummy` keep their stored values.

| Actuator | Current loop | Velocity filter gain | Current limit | Largest `kd` |
|---|---|---|---|---|
| `rs-00` | 200 Hz | 0.025 (80 Hz) | 15.5 A | 2 |
| `rs-02` | 200 Hz | 0.025 (80 Hz) | 23 A | 5 |
| `rs-05` | 200 Hz | 0.025 (80 Hz) | 11 A | 0.5 |
| `rs-06` | 400 Hz | 0.1 (factory value) | 57 A | 12 |

With these gains, the actuators can ring at a `kd` above the limit in the table. Before you install this description on a robot, make sure that its controllers stay within the limits.

## Args

| Arg | Default | Variants | Function |
|---|---|---|---|
| `use_mock_hardware` | `true` | all four | Selects the backend. |
| `sim_mujoco` | `false` | all four | Selects the backend. |
| `can_interface_left` | `can0`, bipeds `can2` | all four | CAN interface of the left side. |
| `can_interface_right` | `can1`, bipeds `can3` | all four | CAN interface of the right side. |
| `calibration_file` | `""` | all four | Calibration file of `RobstrideSystem`. |
| `imu_port` | `/dev/ttyUSB0` | bipeds | Serial port of the base IMU. |
| `imu_mount_rpy` | `0 0 0` | bipeds | Orientation of the IMU in the pelvis frame, as roll, pitch and yaw in rad. The IMU driver turns its readings into the pelvis frame. |

## Base IMU of the bipeds

The `LiteBipedIMU` sensor block gives the `base_imu` sensor:

- With `sim_mujoco:=true`, `MujocoSystem` reads the `base_quat`, `base_gyro` and `base_accel` sensors of the MJCF.
- On the real robot, `humanoid_devices_witmotion/WitImuSensor` reads the IMU on `imu_port`.
- With mock hardware, the block does not exist.

The two blocks have the same interfaces, so `imu_sensor_broadcaster` works in the same way with both.
