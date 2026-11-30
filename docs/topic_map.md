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
| `/cmd_vel` | To be verified | Velocity commands sent to the robot | Observed; verify type |
| `/joint_states` | `sensor_msgs/msg/JointState` | Robot joint positions and velocities | Observed; verify type |
| `/tf` | `tf2_msgs/msg/TFMessage` | Dynamic coordinate-frame transformations | Observed; verify type |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Static coordinate-frame transformations | Observed; verify type |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation time | Observed; verify type |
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

## 3. Planned Project Topics

These topics belong to the proposed localization architecture. They should appear in the live ROS graph only after their corresponding nodes have been implemented and launched.

| Topic | Planned message type | Publisher | Purpose |
|---|---|---|---|
| `/odom_noisy` | `nav_msgs/msg/Odometry` | `corrupt_odom` | Odometry measurements with an injected 2% speed scale error |
| `/imu_noisy` | `sensor_msgs/msg/Imu` | `corrupt_imu` | IMU measurements with an injected gyroscope bias |
| `/ekf/odom` | `nav_msgs/msg/Odometry` | `ekf_node` | Pose estimate produced by the EKF |
| `/dr/odom` | `nav_msgs/msg/Odometry` | Dead-reckoning estimator | Pose estimate without LiDAR landmark corrections |
| `/cmd_vel` | To be verified | `waypoint_driver` | Velocity commands used to drive the robot through the warehouse |

The final message types and topic names may change as the implementation develops.

## 4. Data Flow

### Sensor inputs

- `/odom`: provides the robot's original simulated wheel-odometry estimate.
- `/imu`: provides angular velocity and linear acceleration measurements.
- `/scan`: provides LiDAR range measurements used to identify known warehouse pillars.

### Sensor corruption

- `corrupt_odom` subscribes to `/odom` and publishes the modified measurements on `/odom_noisy`.
- `corrupt_imu` subscribes to `/imu` and publishes the modified measurements on `/imu_noisy`.

### Localization

- `ekf_node` uses `/odom_noisy`, `/imu_noisy` and `/scan`.
- The EKF publishes its estimated robot pose on `/ekf/odom`.
- The dead-reckoning estimator publishes its estimate on `/dr/odom`.

### Evaluation

The evaluator compares the localization estimates against Gazebo ground truth.

Ground truth is reserved for evaluation and waypoint driving. It must not be used as an input to either localization estimator.

## 5. Verification Commands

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

## 6. Implementation Status

| Component | Status |
|---|---|
| TurtleBot3 Gazebo simulation | Verified running |
| Initial topic discovery | Completed |
| Existing topic message-type verification | Pending |
| Odometry corruption node | Not implemented |
| IMU corruption node | Not implemented |
| EKF localization node | Not implemented |
| Dead-reckoning estimator | Not implemented |
| LiDAR landmark detection | Not implemented |
| Ground-truth evaluator | Not implemented |
| Experimental CSV logging | Not implemented |

## 7. Update Policy

Update this document whenever:

- A new ROS 2 topic is introduced.
- A topic's message type changes.
- A publisher or subscriber is added or removed.
- A planned topic becomes operational.
- The localization architecture changes.

Only mark a topic as implemented after verifying that it appears in the running ROS 2 graph.
