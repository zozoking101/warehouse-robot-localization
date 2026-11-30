# Warehouse Robot Localization by Sensor Fusion (EKF)

## Project Overview

This project develops a simulated warehouse mobile robot whose position and orientation are estimated using an Extended Kalman Filter (EKF).

The system uses a TurtleBot3 robot in a Gazebo warehouse environment. It combines wheel odometry, gyroscope measurements and LiDAR observations of known landmarks to estimate the robot's pose.

To evaluate the localization system under realistic conditions, controlled errors are introduced into the simulated odometry and IMU measurements. The EKF estimate is then compared against simulator ground truth to measure localization accuracy.

The project also investigates the effect of sensor noise, gyroscope bias and moving obstacles on localization performance.

**Project status:** In development.

## Objectives

- Build a simulated warehouse environment containing shelves, six known pillars and two moving obstacles.
- Simulate a TurtleBot3 Waffle mobile robot navigating the environment.
- Introduce a 2% wheel-odometry speed scale error.
- Introduce a controlled gyroscope bias into the IMU measurements.
- Implement an Extended Kalman Filter to estimate the robot's position, orientation and relevant sensor bias.
- Use LiDAR observations of known pillars to correct accumulated odometry drift.
- Compare EKF localization against dead reckoning and simulator ground truth.
- Evaluate localization performance under controlled sensor faults.
- Generate CSV logs and plots showing position and heading errors.

## System Architecture

The planned architecture is shown below.

```mermaid
flowchart TD
    A[Gazebo Warehouse World] --> B[TurtleBot3 Waffle]

    B --> C[/odom]
    B --> D[/imu]
    B --> E[/scan]

    C --> F[corrupt_odom]
    D --> G[corrupt_imu]

    F --> H[/odom_noisy]
    G --> I[/imu_noisy]

    H --> J[EKF Node]
    I --> J
    E --> J

    J --> K[/ekf/odom]
    H --> L[Dead Reckoning]
    L --> M[/dr/odom]

    A --> N[Ground Truth Pose]
    N --> O[Evaluator]
    K --> O
    M --> O

    P[Waypoint Driver] --> Q[/cmd_vel]
    Q --> B

    O --> R[CSV Logs and Plots]
```

### Main Components

| Component | Responsibility |
|---|---|
| Gazebo warehouse world | Simulates the warehouse, robot, pillars and moving obstacles |
| TurtleBot3 Waffle | Provides simulated wheel odometry, IMU and LiDAR measurements |
| `corrupt_odom` | Introduces a controlled wheel-odometry scale error |
| `corrupt_imu` | Introduces a controlled gyroscope bias |
| `ekf_node` | Fuses noisy odometry, IMU and LiDAR landmark observations |
| Dead-reckoning estimator | Provides a comparison estimate without landmark corrections |
| Waypoint driver | Drives the robot through a predefined route |
| Evaluator | Compares estimated poses against simulator ground truth |
| Results pipeline | Saves experimental data and generates plots |

**Ground-truth isolation:** Ground truth is reserved for evaluation and waypoint driving. It must not be used as an input to the EKF or dead-reckoning estimator.

## ROS 2 Topics

The simulation currently exposes topics including:

- `/odom`
- `/imu`
- `/scan`
- `/cmd_vel`
- `/joint_states`
- `/tf`
- `/tf_static`
- `/clock`
- `/camera/image_raw`
- `/camera/camera_info`

The project will introduce additional topics, including:

- `/odom_noisy`
- `/imu_noisy`
- `/ekf/odom`
- `/dr/odom`

See [`docs/topic_map.md`](docs/topic_map.md) for the topic reference and implementation status.

## Technology Stack

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- TurtleBot3 Waffle
- Python
- `rclpy`
- NumPy
- Matplotlib
- Git and GitHub

## Repository Structure

```text
warehouse-robot-localization/
├── README.md
├── LICENSE
├── docs/
│   ├── deviations.md
│   ├── topic_map.md
│   └── figures/
├── config/
├── results/
│   ├── csv/
│   └── plots/
└── warehouse_ws/
    └── src/
        └── wh_localization/
            ├── package.xml
            ├── setup.py
            ├── setup.cfg
            ├── resource/
            ├── wh_localization/
            ├── worlds/
            ├── launch/
            ├── config/
            └── scripts/
```

## Setup and Installation

### Prerequisites

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- TurtleBot3 packages
- Git

### Clone the repository

```bash
git clone <YOUR_GITHUB_REPOSITORY_URL>
cd warehouse-robot-localization
```

### Configure ROS 2

```bash
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle
```

### Build the workspace

```bash
cd warehouse_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### Run the simulation

The final launch command will be documented here once the custom warehouse world and launch files have been implemented.

## Experimental Methodology

The localization system will be evaluated using controlled experiments.

Planned sensor faults:

| Sensor | Injected error |
|---|---|
| Wheel odometry | 2% speed scale error |
| Gyroscope | Constant bias |

The following localization approaches will be compared:

1. Dead reckoning using corrupted odometry and IMU measurements.
2. EKF localization using odometry, IMU and LiDAR landmark observations.

The evaluator will compare estimated position and heading against simulator ground truth.

### Evaluation Metrics

- Position error (metres)
- Heading error (degrees or radians)
- Root Mean Square Error (RMSE)
- Mean absolute error (MAE)
- Gyroscope bias estimation error
- Localization performance under different sensor fault conditions

## Results

Experimental results will be added as the implementation progresses.

| Experiment | Position RMSE | Heading RMSE | Status |
|---|---:|---:|---|
| Dead reckoning | Pending | Pending | Not implemented |
| EKF sensor fusion | Pending | Pending | Not implemented |

Plots and CSV logs will be stored in `results/`.

## Limitations

Known limitations and experimental assumptions will be documented as they are identified.

Potential limitations include:

- Dependence on the accuracy of the simulated sensor models.
- Dependence on reliable detection and association of known LiDAR landmarks.
- Sensitivity to incorrect sensor-noise and process-noise parameters.
- Differences between simulated and physical robot behaviour.

## Future Improvements

- Test different levels of odometry and IMU noise.
- Evaluate localization with missing or incorrectly detected landmarks.
- Investigate the effect of moving obstacles on LiDAR landmark detection.
- Compare EKF performance with alternative localization approaches.
- Extend the system to more complex warehouse layouts.

## License

This project is licensed under the MIT License. See [`LICENSE`](LICENSE) for details.
