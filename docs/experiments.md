# Localization Experiments

## 1. Purpose

This document records the localization experiments conducted for the Warehouse Robot Localization project.

It separates:

1. EKF core reference-harness results.
2. ROS 2 localization integration and smoke-test results.
3. Exploratory development and diagnostic experiments.
4. The formal experiment matrix defined in Experiment 4.

Development and diagnostic runs are retained for engineering reference. They are not treated as formal benchmark results unless they follow the controlled experiment configurations and procedures defined in Experiment 4.

---

## 2. Experiment 1: EKF Core Reference Validation

### 2.1 Configuration

The EKF core uses the following state vector:

```text
[x, y, theta, gyro_bias]
```

Reference configuration:

| Parameter | Value |
|---|---:|
| State variables | 4 |
| Known warehouse landmarks | 6 |
| Linear speed scaling error | 2% |
| Angular speed scaling error | 5% |
| Injected gyroscope bias | 0.02 rad/s |
| False-object observation rate | 30% |
| Chi-square NIS gate | 9.21 |
| Reference simulation duration | 300 seconds |

The false-object observation rate and reference duration describe the reference harness configuration. They should not be interpreted as verified properties of the Gazebo simulation.

### 2.2 Reference Results

| Localization approach | Reference position RMSE |
|---|---:|
| Odometry-only dead reckoning | 7.09 m |
| Gyro-corrected prediction without landmarks | 8.71 m |
| EKF with landmark corrections | 0.029 m |

Reference estimated gyroscope bias:

```text
0.0213 rad/s
```

These values are reference-harness results, not results from the ROS 2 Gazebo experiment.

### 2.3 Gazebo Integration Results

The actual ROS 2 results are recorded separately in Section 4 and in the Experiment 4 matrix.

---

## 3. Experiment 2: ROS 2 EKF Node Integration

### 3.1 Configuration

| Parameter | Configuration |
|---|---|
| EKF odometry input | `/odom_noisy` |
| EKF IMU input | `/imu_noisy` |
| EKF LiDAR input | `/scan` |
| EKF output | `/ekf/odom` |
| Dead-reckoning output | `/dr/odom` |
| Initial X position | -9.0 m |
| Initial Y position | 0.0 m |
| Initial heading | 0.0 rad |
| Landmark count | 6 |
| NIS gating threshold | 9.21 |
| Simulation time | Enabled |

Both localization estimates are published by `ekf_node`.

The dead-reckoning estimate integrates noisy wheel odometry without landmark corrections.

### 3.2 Integration Verification

| Test | Status |
|---|---|
| EKF node starts successfully | Verified |
| `/ekf/odom` publishes | Verified |
| `/dr/odom` publishes | Verified |
| EKF subscribes to `/odom_noisy` | Implemented |
| EKF subscribes to `/imu_noisy` | Implemented |
| EKF subscribes to `/scan` | Implemented |
| Six warehouse landmarks loaded | Implemented |
| Landmark observations extracted | Verified during experiments |
| Landmark associations performed | Verified during experiments |
| Landmark updates accepted and rejected | Verified during experiments |
| Ground-truth pose received by evaluator | Verified |
| CSV experiment logging | Verified |

### 3.3 Initial Localization Baseline: `test_s0`

This was an initial integration and localization run using the ROS 2 experiment workflow.

**Configuration**

| Parameter | Value |
|---|---|
| Run name | `test` |
| Random seed | 0 |
| Duration | 375.30 seconds |
| Samples | 3,754 |
| Ground truth | Gazebo Waffle model pose |
| Localization estimates | EKF and dead reckoning |

**Position results**

| Metric | EKF | Dead reckoning |
|---|---:|---:|
| Position RMSE | 10.3526 m | 8.3409 m |
| Mean position error | 9.3963 m | 7.4030 m |
| Maximum position error | 19.0012 m | 16.0406 m |
| Median position error | 8.4965 m | 7.3355 m |

**Observation**

The initial EKF position RMSE was approximately 24.1% higher than the dead-reckoning RMSE.

This showed that the integrated landmark-assisted localization pipeline was not yet producing the expected improvement over dead reckoning.

The run was retained as an initial debugging baseline. It is not evidence of successful EKF performance.

---

## 4. Experiment 3: Experiment Launch and Verification

### 4.1 Experiment Orchestration

The experiment workflow is controlled by:

```text
warehouse_ws/src/wh_localization/launch/run_experiment.launch.py
```

Gazebo is started independently. The experiment launch file then starts the required localization, sensor corruption, navigation and evaluation nodes.

**Terminal 1: Start the simulation**

```bash
source /opt/ros/jazzy/setup.bash
source ~/robotics/warehouse-robot-localization/warehouse_ws/install/setup.bash

export TURTLEBOT3_MODEL=waffle

ros2 launch wh_localization sim.launch.py
```

**Terminal 2: Start an experiment**

```bash
cd ~/robotics/warehouse-robot-localization

source /opt/ros/jazzy/setup.bash
source warehouse_ws/install/setup.bash

ros2 launch wh_localization run_experiment.launch.py \
  run_name:=test \
  seed:=0
```

### 4.2 Nodes Started by the Experiment Launch

The experiment launch file starts:

| Node | Responsibility |
|---|---|
| `obstacle_patrol` | Controls the movement of the two warehouse obstacles |
| `corrupt_odom` | Injects controlled scaling errors and noise into wheel odometry |
| `corrupt_imu` | Injects gyroscope bias and noise into IMU measurements |
| `ekf_node` | Performs EKF localization and dead-reckoning calculations |
| `evaluator` | Records ground truth and localization estimates to CSV |
| `waypoint_driver` | Drives the Waffle through the configured warehouse route |
| `parameter_bridge` | Bridges obstacle velocity commands and Waffle ground truth between Gazebo and ROS 2 |

### 4.3 Launch Parameters

| Parameter | Default | Purpose |
|---|---|---|
| `run_name` | `baseline` | Experiment identifier |
| `seed` | `0` | Random generator seed |
| `gyro_bias` | `0.02` | Injected Z-axis gyro bias in rad/s |
| `use_landmarks` | `true` | Enable or disable landmark updates |
| `use_gyro` | `true` | Select IMU or odometry yaw rate |
| `patrol` | `true` | Enable or disable obstacle patrol |
| `robot_frame` | `waffle` | Ground-truth robot frame |
| `laps` | `3` | Number of route laps |
| `stamped` | `true` | Use `geometry_msgs/msg/TwistStamped` velocity commands |

### 4.4 Ground-Truth Integration

Gazebo ground truth is exposed through:

```text
/model/waffle/pose
```

The Gazebo source type is `gz.msgs.Pose_V`. The ROS 2 bridge publishes it as `tf2_msgs/msg/TFMessage`.

The local TurtleBot3 Waffle SDF includes a pose publisher plugin.

Ground truth is used by the waypoint driver for navigation and by the evaluator for performance measurement. It is not used as an input to the EKF or dead-reckoning calculations.

### 4.5 Experiment Output

Experiment CSV files are saved using:

```text
results/<run_name>_s<seed>.csv
```

The evaluator records ground-truth, EKF and dead-reckoning positions and orientations.

The waypoint driver reports:

```text
route finished - stop the run with Ctrl+C
```

Press `Ctrl+C` to stop the experiment and allow the nodes to shut down.

### 4.6 Experiment Verification Results

The experiment workflow was exercised using:

```text
run_name = test
seed = 0
```

Verified observations:

- Gazebo simulation started independently.
- The experiment launch file started the required nodes.
- The robot completed the configured waypoint route.
- The waypoint driver reported route completion.
- The evaluator generated `results/test_s0.csv`.
- The EKF published its estimate on `/ekf/odom`.
- Dead reckoning published its estimate on `/dr/odom`.

**Experiment status: Implemented and smoke-tested.**

---

## 5. Preliminary Development and Diagnostic Results

This section records experiments conducted while investigating the initial localization performance.

These runs used different configurations and, in some cases, temporary diagnostic code modifications. They are not a controlled comparison and must not be treated as formal Experiment 4 benchmark results.

### 5.1 Zero-Bias Localization Check: `zero_bias_check_s0`

**Configuration**

- Injected gyro bias: 0.0 rad/s
- Landmark updates: enabled
- Gyroscope input: enabled
- Random seed: 0

**Results**

| Metric | EKF | Dead reckoning |
|---|---:|---:|
| Position RMSE | 5.0474 m | 8.4320 m |
| Mean position error | 4.2684 m | 7.3892 m |
| Mean absolute heading error | 39.37° | 93.69° |

Estimated gyro bias at shutdown:

```text
-0.004521 rad/s
```

**Observation**

The EKF achieved a lower position RMSE than dead reckoning in this run. However, heading drift remained significant and required further investigation.

### 5.2 Gyro-Bias Evolution: `bias_evolution_s0`

**Configuration**

- Injected gyro bias: 0.0 rad/s
- Landmark updates: enabled
- Gyroscope input: enabled
- Random seed: 0

**Diagnostics**

| Measurement | Result |
|---|---:|
| Minimum estimated bias | -0.005863 rad/s |
| Maximum estimated bias | +0.020738 rad/s |
| Final estimated bias | +0.018120 rad/s |
| Final EKF unwrapped heading error | -263.35° |
| Final dead-reckoning unwrapped heading error | +237.15° |

**Observation**

The filter estimated a positive gyro bias even though the injected bias was zero.

Because the prediction equation subtracts the estimated bias from the measured angular rate, an inaccurate positive bias estimate can reduce the predicted angular velocity.

This run motivated further investigation of landmark-induced bias estimation.

### 5.3 Bias-Frozen Diagnostic: `bias_frozen_s0`

A temporary change was introduced to prevent landmark updates from modifying the gyro-bias state:

```python
K[3, :] = 0.0
```

This change was used only for diagnosis. It is not part of the normal EKF implementation.

**Results**

- Estimated gyro bias remained at 0.000000 rad/s.
- Final unwrapped EKF heading error: -43.83°.

**Observation**

Freezing landmark-based bias correction substantially reduced the heading drift observed in the earlier `bias_evolution_s0` run.

However, heading errors remained. This indicated that direct landmark pose corrections also required investigation.

### 5.4 Landmark Update Trace: `landmark_update_trace_s0`

This diagnostic run also used the temporary bias-freeze modification.

**Landmark diagnostics**

| Measurement | Result |
|---|---:|
| LiDAR scans | 5,121 |
| Detected clusters | 5,482 |
| Associated observations | 1,149 |
| Accepted landmark updates | 834 |
| Rejected landmark updates | 315 |
| Duplicate associations | 34 |

**Yaw correction diagnostics**

| Measurement | Result |
|---|---:|
| Total signed yaw correction | +0.275937 rad |
| Total absolute yaw correction | 3.284154 rad |
| Largest individual yaw correction | 0.336389 rad |
| Largest individual yaw correction in degrees | +19.27° |

The largest recorded correction occurred at approximately 146.00 seconds and was associated with landmark index 2 at coordinates `(0.0, -5.5)`.

| Measurement | Result |
|---|---:|
| Bearing residual | -24.61° |
| Range residual | -0.190 m |
| NIS | 9.013 |
| NIS acceptance threshold | 9.21 |
| Duplicate association | False |

The observation passed the statistical gate despite producing a large heading correction.

**Observation**

The diagnostic results showed that accepted landmark measurements could produce substantial pose corrections. Incorrect associations, measurement geometry and covariance behaviour remained possible contributors.

These observations were retained for future estimator validation. No final parameter tuning or correction is claimed from these runs.

### 5.5 Development Results Policy

The CSV files generated during development are retained separately from the formal experiment results.

Development results are stored under:

```text
results/development/
```

The temporary bias-freeze modification and diagnostic instrumentation are excluded from the normal EKF implementation and from the formal experiment configuration.

---

## 6. Experiment 4: Formal Experiment Matrix

### 6.1 Objectives

The formal experiment matrix evaluates how the localization system responds to changes in:

- Landmark observations.
- Gyroscope measurements.
- Injected gyroscope bias.
- Dynamic versus static obstacles.

Each experiment begins from the same warehouse and robot initial conditions.

### 6.2 Experiment Configurations

| ID | Experiment | Configuration | Seeds |
|---|---|---|---|
| E1 | Baseline | Landmarks enabled, gyro enabled, bias 0.02 rad/s, obstacles patrolling | 0–4 |
| E2 | No landmarks | `use_landmarks:=false` | 0–4 |
| E3 | No gyro | `use_gyro:=false` | 0–4 |
| E4a | Zero gyro bias | `gyro_bias:=0.0` | 0–2 |
| E4b | Moderate gyro bias | `gyro_bias:=0.05` | 0–2 |
| E4c | High gyro bias | `gyro_bias:=0.10` | 0–2 |
| E5 | Static obstacles | `patrol:=false` | 0–4 |

A total of 29 runs are planned.

Unless overridden in the experiment command, the other launch parameters retain their default values.

### 6.3 Run Commands

E1 — Baseline:

```bash
ros2 launch wh_localization run_experiment.launch.py \
  run_name:=e1_base seed:=0
```

E2 — No landmarks:

```bash
ros2 launch wh_localization run_experiment.launch.py \
  run_name:=e2_nolm seed:=0 use_landmarks:=false
```

E3 — No gyro:

```bash
ros2 launch wh_localization run_experiment.launch.py \
  run_name:=e3_nogyro seed:=0 use_gyro:=false
```

E4a — Zero gyro bias:

```bash
ros2 launch wh_localization run_experiment.launch.py \
  run_name:=e4_b000 seed:=0 gyro_bias:=0.0
```

E4b — Moderate gyro bias:

```bash
ros2 launch wh_localization run_experiment.launch.py \
  run_name:=e4_b005 seed:=0 gyro_bias:=0.05
```

E4c — High gyro bias:

```bash
ros2 launch wh_localization run_experiment.launch.py \
  run_name:=e4_b010 seed:=0 gyro_bias:=0.10
```

E5 — Static obstacles:

```bash
ros2 launch wh_localization run_experiment.launch.py \
  run_name:=e5_static seed:=0 patrol:=false
```

Repeat the relevant commands for the remaining seeds specified in Section 6.2.

### 6.4 Reset Procedure

Between independent runs, stop the experiment launch process using `Ctrl+C`.

Keep the Gazebo simulation active and reset the world:

```bash
gz service -s /world/warehouse/control \
  --reqtype gz.msgs.WorldControl \
  --reptype gz.msgs.Boolean \
  --timeout 3000 \
  --req 'reset: {all: true}'
```

Verify that the Waffle returns to its initial spawn pose:

```text
x = -9.0 m
y = 0.0 m
yaw = 0.0 rad
```

The experiment nodes, including the EKF and evaluator, must be restarted for each run so that their internal states and counters are reinitialised.

If the reset does not return the robot to the required initial pose, restart the Gazebo simulation.

Before beginning the matrix, ensure the normal EKF implementation is active, without temporary diagnostic modifications.

### 6.5 Output Naming

Each run generates a CSV file in:

```text
results/
```

The filename format is:

```text
<run_name>_s<seed>.csv
```

Examples:

```text
e1_base_s0.csv
e1_base_s1.csv
e2_nolm_s0.csv
e3_nogyro_s0.csv
e4_b000_s0.csv
e4_b005_s0.csv
e4_b010_s0.csv
e5_static_s0.csv
```

The formal experiment CSV files are kept separate from exploratory development results.

### 6.6 Evaluation Metrics

The experiments will compare EKF and dead-reckoning estimates against Gazebo ground truth.

The following metrics will be calculated.

| Metric | Description |
|---|---|
| Position RMSE | Root mean square of Euclidean position error |
| Mean position error | Average Euclidean position error |
| Maximum position error | Largest observed Euclidean position error |
| Median position error | Median Euclidean position error |
| Mean absolute heading error | Average absolute wrapped heading difference |
| Final position error | Position error at the final evaluation sample |
| Final heading error | Wrapped heading difference at the final evaluation sample |

For each configuration, results across the specified seeds will be summarised using the mean and standard deviation.

### 6.7 Results Summary

Formal results will be added after completing the 29 runs.

| Experiment | EKF position RMSE | Dead-reckoning position RMSE | EKF mean absolute heading error | Completed seeds |
|---|---:|---:|---:|---|
| E1: Baseline | Pending | Pending | Pending | 0–4 |
| E2: No landmarks | Pending | Pending | Pending | 0–4 |
| E3: No gyro | Pending | Pending | Pending | 0–4 |
| E4a: Bias 0.00 | Pending | Pending | Pending | 0–2 |
| E4b: Bias 0.05 | Pending | Pending | Pending | 0–2 |
| E4c: Bias 0.10 | Pending | Pending | Pending | 0–2 |
| E5: Static obstacles | Pending | Pending | Pending | 0–4 |

### 6.8 Interpretation

The formal results will be used to assess:

- Whether landmark observations improve localization accuracy.
- How much the gyroscope contributes to heading estimation.
- How estimated gyro bias responds to different injected bias levels.
- How obstacle movement affects localization performance.
- Whether performance is consistent across random seeds.

Conclusions will be added after the complete experiment matrix has been evaluated.

**Experiment 4 status: Pending.**

---

## 7. Overall Project Experiment Status

| Stage | Status |
|---|---|
| EKF core reference validation | Completed |
| ROS 2 EKF integration | Implemented and exercised |
| Dead-reckoning integration | Implemented and exercised |
| Ground-truth evaluator | Implemented and exercised |
| Experiment launch orchestration | Implemented and smoke-tested |
| Initial localization baseline | Recorded |
| Exploratory EKF diagnostics | Recorded |
| Formal Experiment 4 matrix | Pending |
| Final localization performance analysis | Pending |

## 8. Conclusion

The project has progressed from an offline EKF implementation to an integrated ROS 2 warehouse simulation with sensor corruption, landmark-assisted localization, dead reckoning, waypoint navigation and ground-truth evaluation.

The initial Gazebo results revealed areas requiring further estimator validation. Preliminary diagnostic experiments investigated gyro-bias estimation and landmark measurement corrections.

The next validation stage is the controlled Experiment 4 matrix. Its results will provide the basis for the final comparison of EKF and dead-reckoning performance.

