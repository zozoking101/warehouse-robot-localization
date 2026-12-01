# ROS 2 Topic Map

## 1. Purpose

This document describes the ROS 2 topics used by the Warehouse Robot Localization project.

It records the topics exposed by the initial TurtleBot3 Gazebo simulation and identifies additional topics planned for the sensor-fusion architecture.

Topic types and publisher/subscriber details must be verified against the running ROS 2 graph before being treated as confirmed.

## 2. Existing Simulation Topics

The following topics were observed using:

```bash
ros2 topic list
```

| Topic | Expected message type | Purpose | Status |
|---|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | Robot wheel-odometry estimate | Observed; verify type |
| `/imu` | `sensor_msgs/msg/Imu` | Linear acceleration and angular velocity measurements | Observed; verify type |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR distance measurements | Observed; verify type |
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Velocity commands sent to the robot | Observed; verify type |
| `/joint_states` | `sensor_msgs/msg/JointState` | Robot joint positions and velocities | Observed; verify type |
| `/tf` | `tf2_msgs/msg/TFMessage` | Dynamic coordinate-frame transformations | Observed; verify type |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Static coordinate-frame transformations | Observed; verify type |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation time | Observed; verify type |
| `/obs1/cmd_vel` | `geometry_msgs/msg/Twist` | Velocity commands controlling obstacle 1's patrol movement | Observed; publishing commands |
| `/obs2/cmd_vel` | `geometry_msgs/msg/Twist` | Velocity commands controlling obstacle 2's patrol movement | Observed; publishing commands |
| `/world/warehouse/dynamic_pose/info` | `tf2_msgs/msg/TFMessage` (ROS 2 bridge) / `gz.msgs.Pose_V` (Gazebo source) | Gazebo ground-truth poses for models and links, including the Waffle robot | Gazebo source verified; Waffle identified as `waffle` (entity ID 158); ROS 2 TF conversion does not preserve frame names |
| `/odom_noisy` | `nav_msgs/msg/Odometry` | Wheel odometry with controlled speed scaling error and Gaussian noise | Verified; published by `corrupt_odom` |
| `/imu_noisy` | `sensor_msgs/msg/Imu` | IMU data with controlled Z-axis gyro bias and Gaussian noise | Verified; published by `corrupt_imu` |
| `/robot_description` | To be verified | Robot description data | Observed; verify type |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera calibration information | Observed; verify type |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Raw camera images | Observed; verify type |
| `/camera/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | Compressed camera images | Observed; verify type |
| `/camera/image_raw/compressedDepth` | To be verified | Depth-compressed camera image transport | Observed; verify type |
| `/camera/image_raw/theora` | To be verified | Theora camera image transport | Observed; verify type |
| `/camera/image_raw/zstd` | To be verified | Zstandard-compressed camera image transport | Observed; verify type |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | Notifications of ROS parameter changes | Observed; verify type |
| `/rosout` | `rcl_interfaces/msg/Log` | ROS logging messages | Observed; verify type |

**Note:** The message types above are expected standard types where indicated. Confirm them using the commands in Section 5 before treating them as verified.

### Measured Rates (initial run, 2026-12-01)

Measured in WSL2 with a single `ros_gz_bridge` (`turtlebot3_waffle_bridge.yaml`) and one publisher per topic.

Simulation speed: average Real Time Factor ~0.12 over the run (245 s sim time in 2106 s real time). This is below the 0.5 target, so the simulation is running slowly.

| Topic | Wall-clock rate | Sim-time rate | Status |
|---|---|---|---|
| `/scan` | ~1.2 Hz | 10.0 Hz (`--use-sim-time`) | Verified |
| `/imu` | ~24 Hz | 200.0 Hz (`--use-sim-time`) | Verified |
| `/odom` | ~6.2 Hz | 50.0 Hz (`--use-sim-time`) | Verified |

Rates must be re-measured with `--use-sim-time` or after improving the RTF before they are used to tune the EKF.

Wall-clock rates are low only because of the low RTF. Sim-time rates are the ones to use for EKF tuning. Measure `/imu` and `/odom` with:

    ros2 topic hz /imu --use-sim-time
    ros2 topic hz /odom --use-sim-time

## 3. Planned Project Topics

These topics belong to the proposed localization architecture. They should appear in the live ROS graph only after their corresponding nodes have been implemented and launched.

| Topic | Planned message type | Publisher | Purpose |
|---|---|---|---|
| `/odom_noisy` | `nav_msgs/msg/Odometry` | `corrupt_odom` | Odometry measurements with an injected 2% speed scale error |
| `/imu_noisy` | `sensor_msgs/msg/Imu` | `corrupt_imu` | IMU measurements with an injected gyroscope bias |
| `/ekf/odom` | `nav_msgs/msg/Odometry` | `ekf_node` | Pose estimate produced by the EKF |
| `/dr/odom` | `nav_msgs/msg/Odometry` | Dead-reckoning estimator | Pose estimate without LiDAR landmark corrections |
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | `waypoint_driver` | Velocity commands used to drive the robot through the warehouse |

The final message types and topic names may change as the implementation develops.

## 4. Robot Configuration

### Initial Spawn Pose

The TurtleBot3 Waffle is spawned in the Gazebo warehouse world at:

| Parameter | Value |
|---|---:|
| X position | -9.0 m |
| Y position | 0.0 m |
| Yaw | 0.0 rad |

The initial pose is expressed in the warehouse world coordinate frame.

The EKF and dead-reckoning estimators will use this initial pose for their state initialization. Gazebo ground truth will only be used by the evaluator and waypoint driver, not by the estimators.

### LiDAR and Robot Model

| Parameter | Value | Source |
|---|---|---|
| LiDAR frame | `base_scan` | `ros2 topic echo /scan --once` |
| Robot base frame | `base_link` | `tf2_echo` |
| LiDAR offset from `base_link` (x, y, z) | -0.064 m, 0.000 m, 0.122 m | `ros2 run tf2_ros tf2_echo base_link base_scan` |
| LiDAR rotation relative to `base_link` | 0 rad (roll, pitch, yaw) | `tf2_echo` |
| Gazebo model name | `waffle` | `gz model --list` |

The filter uses the LiDAR x offset of -0.064 m to convert scan points from the LiDAR frame into the robot frame. This differs from the -0.032 m shown in the implementation guide, so use the measured value.

The Gazebo world also contains `ground`, four walls, `shelf0`-`shelf1`, `pillar0`-`pillar5` and `obs1`-`obs2`. The `waffle` model is the robot.

## 5. Data Flow

### Sensor inputs

- `/odom`: wheel-odometry estimate, 50 Hz (sim time).
- `/imu`: angular velocity and linear acceleration, 200 Hz (sim time).
- `/scan`: LiDAR range measurements used to identify known warehouse pillars, 10 Hz (sim time).

### Sensor corruption

- `corrupt_odom` subscribes to `/odom` and publishes the modified measurements on `/odom_noisy`.
- `corrupt_imu` subscribes to `/imu` and publishes the modified measurements on `/imu_noisy`.

#### Sensor corruption configuration

| Parameter | Wheel Odometry | IMU |
|---|---|---|
| Input topic | `/odom` | `/imu` |
| Output topic | `/odom_noisy` | `/imu_noisy` |
| Scaling error | Speed: 2%; yaw rate: 5% | N/A |
| Bias | N/A | Z-axis gyro: 0.02 rad/s |
| Noise standard deviation | Forward speed: 0.03 m/s; yaw rate: 0.05 rad/s | Gyroscope: 0.005 rad/s |
| Random seed | 0 | 1 |

### Localization

- `ekf_node` uses `/odom_noisy`, `/imu_noisy` and `/scan`.
- The EKF publishes its estimated robot pose on `/ekf/odom`.
- The dead-reckoning estimator publishes its estimate on `/dr/odom`.
- All nodes must run with `use_sim_time:=true`.

### Evaluation

The evaluator compares the localization estimates against Gazebo ground truth.

Ground truth is reserved for evaluation and waypoint driving. It must not be used as an input to either localization estimator.

## 6. Verification Commands

Run these commands while the TurtleBot3 simulation is active.

### List all available topics

```bash
ros2 topic list
```

### Check the message type of an individual topic

```bash
ros2 topic type /odom
ros2 topic type /imu
ros2 topic type /scan
ros2 topic type /cmd_vel
```

Repeat for other topics as required.

### Inspect publishers and subscribers

```bash
ros2 topic info /odom
ros2 topic info /imu
ros2 topic info /scan
ros2 topic info /cmd_vel
```

For more detailed endpoint information:

```bash
ros2 topic info -v /cmd_vel
```

### Inspect live messages

```bash
ros2 topic echo /odom
ros2 topic echo /imu
ros2 topic echo /scan --once
```

Press `Ctrl + C` to stop a continuously running command.

### Measure rates in simulation time

```bash
ros2 topic hz /scan --use-sim-time
```
## 7. Implementation Status

| Component | Status |
|---|---|
| TurtleBot3 Gazebo simulation | Verified running (low RTF ~0.12; performance fix pending) |
| Initial topic discovery | Completed |
| Existing topic message-type verification | Pending (`ros2 topic type` checks) |
| `/scan` rate verification | Verified: 10 Hz in sim time |
| `/imu` rate verification | Verified: 200 Hz in sim time |
| `/odom` rate verification | Verified: 50 Hz in sim time |
| LiDAR frame, offset and model name recorded | Completed |
| Source of unexplained `/cmd_vel` motion | Open (`ros2 topic info -v /cmd_vel`) |
| Odometry corruption node | Implemented; output verification pending |
| IMU corruption node | Implemented; output verification pending |
| EKF localization node | Not implemented |
| Dead-reckoning estimator | Not implemented |
| LiDAR landmark detection | Not implemented |
| Ground-truth evaluator | Not implemented |
| Experimental CSV logging | Not implemented |

## 8. Update Policy

Update this document whenever:

- A new ROS 2 topic is introduced.
- A topic's message type changes.
- A publisher or subscriber is added or removed.
- A planned topic becomes operational.
- The localization architecture changes.

Only mark a topic as implemented after verifying that it appears in the running ROS 2 graph.