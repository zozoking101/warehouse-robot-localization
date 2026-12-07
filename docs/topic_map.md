# ROS 2 Topic Map

## 1. Purpose

This document describes the ROS 2 topics used by the Warehouse Robot Localization project.

It covers the TurtleBot3 Waffle simulation, sensor corruption pipeline, localization outputs, ground-truth integration and experiment evaluation.

The topic inventory distinguishes between topics provided by the simulation and topics introduced by the localization architecture. Topic types and endpoint information should be confirmed against the running ROS 2 graph when changes are made.

## 2. Simulation Topics

The following topics are provided by the TurtleBot3 Gazebo simulation or its ROS-Gazebo bridges.

| Topic | ROS message type | Purpose | Status |
|---|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | Wheel-odometry measurements | Verified |
| `/imu` | `sensor_msgs/msg/Imu` | Linear acceleration and angular velocity measurements | Verified |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR range measurements | Verified |
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Velocity commands sent to the Waffle robot | Verified with `stamped:=true` |
| `/joint_states` | `sensor_msgs/msg/JointState` | Robot joint positions and velocities | Observed |
| `/tf` | `tf2_msgs/msg/TFMessage` | Dynamic coordinate-frame transformations | Observed |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Static coordinate-frame transformations | Observed |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo simulation time | Observed |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera calibration information | Observed |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Raw camera images | Observed |
| `/camera/image_raw/compressed` | To be verified | Compressed camera image transport | Observed |
| `/camera/image_raw/compressedDepth` | To be verified | Depth-compressed image transport | Observed |
| `/camera/image_raw/theora` | To be verified | Theora image transport | Observed |
| `/camera/image_raw/zstd` | To be verified | Zstandard-compressed image transport | Observed |
| `/robot_description` | To be verified | Robot description data | Observed |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | Notifications of ROS parameter changes | Observed |
| `/rosout` | `rcl_interfaces/msg/Log` | ROS logging messages | Observed |

The camera and robot-description topics are auxiliary simulation topics. They are not currently used by the localization pipeline.

### 2.1 Obstacle Control Topics

The experiment launch starts the obstacle patrol controller and bridges its velocity commands to Gazebo.

| Topic | ROS message type | Publisher | Purpose |
|---|---|---|---|
| `/obs1/cmd_vel` | `geometry_msgs/msg/Twist` | `obstacle_patrol` | Controls obstacle 1 movement |
| `/obs2/cmd_vel` | `geometry_msgs/msg/Twist` | `obstacle_patrol` | Controls obstacle 2 movement |

These topics are used when obstacle patrol is enabled through `patrol:=true`.

### 2.2 Ground-Truth Topic

The Waffle robot's ground-truth pose is exposed through:

| Topic | ROS message type | Gazebo source type | Purpose |
|---|---|---|---|
| `/model/waffle/pose` | `tf2_msgs/msg/TFMessage` | `gz.msgs.Pose_V` | Provides the simulated robot pose |

The topic is created by bridging the Gazebo model pose publisher in the local Waffle model.

The robot is identified by:

```text
child_frame_id: waffle
```

The ground-truth topic is used by:

- `waypoint_driver` for waypoint navigation.
- `evaluator` for localization performance measurement.

Ground truth is not used as an input to the EKF or dead-reckoning calculations.

**Previous implementation:** `/world/warehouse/dynamic_pose/info` was investigated during development but was replaced by `/model/waffle/pose` for the current implementation. It should not be used in the experiment launch configuration.

## 3. Localization and Experiment Topics

The following topics are introduced by the project nodes.

| Topic | ROS message type | Publisher | Subscriber / Consumer | Purpose |
|---|---|---|---|---|
| `/odom_noisy` | `nav_msgs/msg/Odometry` | `corrupt_odom` | `ekf_node` | Wheel odometry with controlled scaling errors and noise |
| `/imu_noisy` | `sensor_msgs/msg/Imu` | `corrupt_imu` | `ekf_node` | IMU measurements with injected gyro bias and noise |
| `/ekf/odom` | `nav_msgs/msg/Odometry` | `ekf_node` | `evaluator` | EKF pose estimate |
| `/dr/odom` | `nav_msgs/msg/Odometry` | `ekf_node` | `evaluator` | Dead-reckoning pose estimate using noisy odometry |
 
The dead-reckoning calculation is implemented within `ekf_node`. It is not a separate ROS executable.

The waypoint driver also publishes velocity commands to `/cmd_vel`.

### 3.1 Sensor Corruption Configuration

The corruption nodes introduce controlled measurement errors to evaluate localization performance.

| Parameter | Wheel odometry | IMU |
|---|---|---|
| Input topic | `/odom` | `/imu` |
| Output topic | `/odom_noisy` | `/imu_noisy` |
| Scaling error | Linear speed: 2%; angular rate: 5% | None |
| Injected bias | None | Z-axis gyro: 0.02 rad/s by default |
| Noise standard deviation | Linear speed: 0.03 m/s; angular rate: 0.05 rad/s | Gyroscope: 0.005 rad/s |
| Random seed | Experiment `seed` argument | Experiment `seed` argument |

The `run_experiment.launch.py` file passes the selected experiment seed to both corruption nodes. The gyro bias is configurable through the `gyro_bias` launch argument.

### 3.2 Localization Data Flow

The main localization pipeline is:

```text
                     Gazebo Warehouse
                            |
              +-------------+-------------+
              |             |             |
            /odom          /imu          /scan
              |             |             |
        corrupt_odom   corrupt_imu        |
              |             |             |
         /odom_noisy    /imu_noisy         |
              |             |             |
              +-------------+-------------+
                            |
                        ekf_node
                            |
                 +----------+----------+
                 |                     |
             /ekf/odom              /dr/odom
                 |                     |
                 +----------+----------+
                            |
                        evaluator
                            |
                  Localization Metrics
```

The evaluator also receives ground truth from `/model/waffle/pose`.

The waypoint driver uses the same ground-truth topic to navigate the robot through the predefined warehouse route.

## 4. Robot and Warehouse Configuration

### 4.1 Initial Spawn Pose

The TurtleBot3 Waffle is spawned in the warehouse at:

| Parameter | Value |
|---|---:|
| X position | -9.0 m |
| Y position | 0.0 m |
| Yaw | 0.0 rad |

The pose is expressed in the warehouse world coordinate frame.

The EKF and dead-reckoning states are initialized using this pose. The evaluator uses Gazebo ground truth to measure localization errors.

### 4.2 Robot Frames and LiDAR Configuration

| Parameter | Value | Source |
|---|---|---|
| Robot model | `waffle` | Gazebo model name |
| Robot base frame | `base_link` | TF inspection |
| LiDAR frame | `base_scan` | `/scan` inspection |
| LiDAR X offset | -0.064 m | TF inspection |
| LiDAR Y offset | 0.000 m | TF inspection |
| LiDAR Z offset | 0.122 m | TF inspection |
| LiDAR rotation | 0 rad roll, pitch and yaw | TF inspection |

The measured LiDAR X offset of -0.064 m is used in the landmark observation processing code to convert LiDAR observations into the robot base frame.

The measured value is used instead of the -0.032 m value appearing in an earlier implementation example.

### 4.3 Warehouse Entities

The warehouse simulation contains:

- Ground plane
- Four boundary walls
- Two shelves: `shelf0` and `shelf1`
- Six pillars: `pillar0` through `pillar5`
- Two moving obstacles: `obs1` and `obs2`
- TurtleBot3 Waffle robot: `waffle`

### 4.4 Landmark Coordinates

The six known pillar landmarks are defined in `config/landmarks.yaml`.

| Landmark index | X (m) | Y (m) |
|---:|---:|---:|
| 0 | -8.0 | -5.0 |
| 1 | -8.0 | 5.0 |
| 2 | 0.0 | -5.5 |
| 3 | 0.0 | 5.5 |
| 4 | 8.0 | -5.0 |
| 5 | 8.0 | 5.0 |

These coordinates are expressed in the warehouse world frame.

## 5. Measured Sensor Rates

### Initial Simulation Measurements — 1 December 2026

The initial topic rates were measured in WSL2 using the TurtleBot3 Waffle Gazebo bridge configuration.

The simulation achieved an approximate Real-Time Factor (RTF) of 0.12 during this measurement.

| Topic | Wall-clock rate | Simulation-time rate |
|---|---:|---:|
| `/scan` | ~1.2 Hz | 10 Hz |
| `/imu` | ~24 Hz | 200 Hz |
| `/odom` | ~6.2 Hz | 50 Hz |

The simulation advanced approximately 245 seconds of simulation time over 2,106 seconds of wall-clock time during the recorded measurement.

The low RTF means wall-clock rates were substantially lower than the configured simulation rates.

Simulation-time rates are the relevant reference when examining sensor timing and configuring the EKF.

These measurements are historical baseline measurements. Actual RTF and wall-clock rates may vary with system load.

### Rate Verification Commands

Measure the topics using simulation time:

```bash
ros2 topic hz /scan --use-sim-time
ros2 topic hz /imu --use-sim-time
ros2 topic hz /odom --use-sim-time
```

## 6. Verification Commands

Run the commands below while the relevant simulation or experiment nodes are active.

### 6.1 List Available Topics

```bash
ros2 topic list
```

### 6.2 Verify Message Types

```bash
ros2 topic type /odom
ros2 topic type /imu
ros2 topic type /scan
ros2 topic type /cmd_vel
ros2 topic type /odom_noisy
ros2 topic type /imu_noisy
ros2 topic type /ekf/odom
ros2 topic type /dr/odom
ros2 topic type /model/waffle/pose
```

### 6.3 Inspect Publishers and Subscribers

```bash
ros2 topic info -v /odom
ros2 topic info -v /imu
ros2 topic info -v /scan
ros2 topic info -v /cmd_vel
ros2 topic info -v /ekf/odom
ros2 topic info -v /dr/odom
```

### 6.4 Inspect Messages

```bash
ros2 topic echo /odom --once
ros2 topic echo /imu --once
ros2 topic echo /scan --once
ros2 topic echo /ekf/odom --once
ros2 topic echo /dr/odom --once
ros2 topic echo /model/waffle/pose --once
```

### 6.5 Measure Topic Rates

```bash
ros2 topic hz /scan --use-sim-time
ros2 topic hz /imu --use-sim-time
ros2 topic hz /odom --use-sim-time
ros2 topic hz /ekf/odom --use-sim-time
ros2 topic hz /dr/odom --use-sim-time
```

Press `Ctrl+C` to stop continuously running commands.

## 7. Implementation Status

| Component | Status |
|---|---|
| Gazebo warehouse simulation | Implemented and running |
| TurtleBot3 Waffle model | Implemented |
| Initial ROS 2 topic discovery | Completed |
| Initial sensor rate measurements | Completed |
| Robot and LiDAR frame measurements | Completed |
| Known landmark configuration | Implemented |
| Odometry corruption node | Implemented |
| IMU corruption node | Implemented |
| EKF core | Implemented |
| ROS 2 EKF node | Implemented and exercised |
| Dead-reckoning calculation | Implemented within `ekf_node` |
| LiDAR cluster extraction and landmark association | Implemented |
| Gazebo ground-truth pose publisher and bridge | Implemented |
| Waypoint driver | Implemented and route tested |
| Experiment evaluator and CSV logging | Implemented and exercised |
| Experiment launch orchestration | Implemented and smoke-tested |
| Formal experiment matrix | Pending Step 2.11 |
| Final localization performance validation | Pending |

## 8. Update Policy

Update this document whenever:

- A new ROS 2 topic is introduced.
- A topic's message type changes.
- A publisher or subscriber is added or removed.
- The simulation or localization architecture changes.
- Sensor rates are re-measured under a different simulation configuration.
- A planned component becomes operational.

Only mark a topic or component as verified after confirming it against the implementation or the running ROS 2 graph.

