# EKF-SLAM from Scratch — ROS 2 + Gazebo

An **Extended Kalman Filter SLAM** implementation built entirely from scratch in Python, without using any existing SLAM libraries. The robot builds a map of its environment and localizes itself within it simultaneously, using only LiDAR scans and wheel odometry.

Built with ROS 2 Humble and Gazebo Classic 11 on Ubuntu 22.04.

---

## Demo

The robot detects landmarks from LiDAR clusters, estimates their positions, and corrects both its own pose and the landmark map in real time as it revisits known locations.

![RViz visualization showing robot trajectory (green path) and detected landmarks (green cylinders)]

---

## How It Works

EKF-SLAM maintains a single state vector that jointly represents the robot pose and all landmark positions:

```
x = [x_r, y_r, θ_r,  x_L0, y_L0,  x_L1, y_L1,  ...]
      robot pose (3)  landmark 0 (2)  landmark 1 (2) ...
```

Every sensor cycle runs four steps:

### 1. Prediction (motion model)
When odometry arrives, the robot computes how much it moved `(rot1, trans, rot2)` and propagates the state forward using a differential-drive motion model. The covariance grows to reflect accumulated uncertainty.

### 2. Landmark extraction
The 360° LiDAR scan is converted to Cartesian points. A distance-based clustering algorithm groups nearby points, and the centroid of each cluster becomes a landmark candidate.

### 3. Data association
Each observed landmark is compared against known landmarks using **Mahalanobis distance** — a distance metric that accounts for uncertainty. If the closest match is within the gate threshold, the observation is associated with that landmark. Otherwise, a new landmark is initialized.

### 4. EKF update
For each matched landmark, the Kalman gain is computed from the observation Jacobian and current covariance. Both the robot pose estimate and the landmark position are corrected simultaneously — this is the core of SLAM.

---

## System Architecture

```
/odom  ──────────────────────────────────────────────────────┐
                                                              ▼
                                                   ┌─────────────────┐
                                                   │   ekf_slam.py   │
/scan  ──────────────────────────────────────────► │                 │
        cluster → landmarks                        │  1. Predict     │
        (range, bearing)                           │  2. Extract     │
                                                   │  3. Associate   │
                                                   │  4. Update      │
                                                   └────────┬────────┘
                                                            │
                          ┌─────────────────────────────────┤
                          ▼                ▼                 ▼
                    /slam/path    /slam/landmarks      /slam/pose
                   (nav_msgs)    (MarkerArray)       (PoseStamped)
```

---

## Repository Structure

```
slam_bot/
├── slam_bot/
│   └── ekf_slam.py          # Full EKF-SLAM implementation
├── urdf/
│   └── robot.urdf.xacro     # Differential drive robot with 2D LiDAR
├── worlds/
│   └── slam_world.world     # Enclosed Gazebo world with obstacles
├── launch/
│   └── slam_bot.launch.py   # Launches Gazebo + robot_state_publisher + spawn
├── config/
│   └── slam_bot.rviz        # RViz config with LiDAR, odometry, path, landmarks
├── setup.py
└── package.xml
```

---

## ROS 2 Topics

| Topic | Type | Description |
|---|---|---|
| `/odom` | `nav_msgs/Odometry` | Wheel odometry from diff drive plugin |
| `/scan` | `sensor_msgs/LaserScan` | 360° LiDAR, 10 Hz, range 0.12–8.0 m |
| `/slam/pose` | `geometry_msgs/PoseStamped` | EKF-estimated robot pose |
| `/slam/path` | `nav_msgs/Path` | Full estimated robot trajectory |
| `/slam/landmarks` | `visualization_msgs/MarkerArray` | Estimated landmark positions |

---

## Robot Specs

| Parameter | Value |
|---|---|
| Body | 30 × 25 × 10 cm |
| Wheel separation | 28 cm |
| Wheel radius | 5 cm |
| LiDAR | 360°, 10 Hz, Gaussian noise σ=0.01 m |
| Drive | Differential drive (gazebo_ros_diff_drive) |

---

## EKF Tuning Parameters

All tuning parameters are at the top of `ekf_slam.py`:

```python
# Motion noise
ALPHA1 = 0.1    # rotation noise from rotation
ALPHA2 = 0.01   # rotation noise from translation
ALPHA3 = 0.01   # translation noise from translation
ALPHA4 = 0.1    # translation noise from rotation

# Sensor noise
SIGMA_R   = 0.1   # range std dev (meters)
SIGMA_PHI = 0.05  # bearing std dev (radians)

# Landmark extraction
CLUSTER_DIST    = 0.3   # max distance between points in a cluster
CLUSTER_MIN_PTS = 3     # min points to form a cluster
MAX_LANDMARKS   = 20    # cap on number of tracked landmarks

# Data association
ASSOCIATION_GATE = 1.5  # Mahalanobis distance threshold
```

---

## Installation

```bash
# Dependencies
sudo apt install ros-humble-gazebo-ros-pkgs \
                 ros-humble-robot-state-publisher \
                 ros-humble-xacro \
                 ros-humble-teleop-twist-keyboard

# Clone and build
cd ~/ros2_ws/src
git clone https://github.com/emiliano-ng/slam-bot.git slam_bot
cd ~/ros2_ws
colcon build --packages-select slam_bot
source install/setup.bash
```

---

## Usage

**Terminal 1 — Gazebo + robot:**
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch slam_bot slam_bot.launch.py
```

**Terminal 2 — EKF-SLAM node:**
```bash
source ~/ros2_ws/install/setup.bash
ros2 run slam_bot ekf_slam
```

**Terminal 3 — RViz:**
```bash
source ~/ros2_ws/install/setup.bash
rviz2 -d ~/ros2_ws/src/slam_bot/config/slam_bot.rviz
```

**Terminal 4 — Teleoperation:**
```bash
source ~/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=cmd_vel
```

Use `i` to move forward, `j`/`l` to turn, `k` to stop.

> **Note:** `ros2 topic list` may hang without `--no-daemon` flag depending on your setup:
> ```bash
> ros2 topic list --no-daemon
> ```

---

## Key Technical Decisions

**Why no SLAM library?**
The goal was to understand the mathematics from first principles — Jacobians, covariance propagation, Mahalanobis distance, and Kalman gain. Using `slam_toolbox` or `cartographer` would black-box all of that.

**Why distance-based clustering for landmark extraction?**
Wall corners and obstacle edges produce consistent point clusters in a 2D LiDAR scan. Centroid-based extraction is simple, fast, and sufficient for a structured indoor environment. More robust alternatives (e.g. RANSAC line extraction) would generalize better to sparse or dynamic environments.

**Why Mahalanobis distance for data association?**
Euclidean distance ignores uncertainty — a landmark seen from far away has a large position uncertainty and should accept a wider match window. Mahalanobis distance naturally scales the gate by the covariance, making association more robust.

**Why a joint state vector?**
The defining property of EKF-SLAM is that robot pose and landmark positions share a single covariance matrix. This captures the correlations between them — when the robot corrects its pose from a landmark observation, the uncertainty of all other landmarks is also updated.

---

## Limitations and Future Work

- Landmark extraction assumes a structured environment — open spaces with few geometric features produce inconsistent clusters
- Data association can fail in areas with many closely spaced landmarks (aliasing)
- The EKF linearizes a nonlinear system — in environments with large rotations, the linearization error accumulates
- Next steps: loop closure detection, particle filter comparison (FastSLAM), and navigation with Nav2

---

## Dependencies

| Dependency | Version |
|---|---|
| ROS 2 | Humble |
| Gazebo Classic | 11 |
| Ubuntu | 22.04 |
| Python | 3.10+ |
| NumPy | ≥ 1.21 |
| gazebo_ros_pkgs | — |
| robot_state_publisher | — |
| xacro | — |
