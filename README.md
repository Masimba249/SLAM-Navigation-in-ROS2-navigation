# 🤖 ROS2 Multi-Robot SLAM + Nav2 Fleet — Gazebo

> A fleet of Waveshare UGV Beast tracked robots that explore a warehouse
> together: each robot runs its own SLAM Toolbox and Nav2 (MPPI), a fleet map
> server merges every robot's map into one shared map, and a central
> coordinator sends each robot to a different unexplored frontier.
> Two hand-written Extended Kalman Filters run on every robot: odometry + IMU
> fusion, and landmark EKF-SLAM, both scored against Gazebo's ground truth.
> Built for ROS2 Humble | Gazebo Harmonic

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)
![SLAM](https://img.shields.io/badge/SLAM-Toolbox-green)
![Nav2](https://img.shields.io/badge/Nav2-MPPI-orange)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-red)
![EKF](https://img.shields.io/badge/EKF-SLAM-purple)
![CI](https://github.com/YOUR_USERNAME/ros2_slam_nav2_amr/actions/workflows/ci.yml/badge.svg)

## 🎥 Demo

![Demo](demo.gif)

*Three UGV Beasts in the warehouse: Gazebo on the left, RViz on the right
with the merged fleet map and each robot's plan in its own colour. GIF at 4×
speed; full-quality recording:
[Video demo 2.webm](Video%20demo%202.webm).*

## 🧭 What it does

Inspired by how warehouse AMR fleets share maps: rather than every robot
mapping the site on its own, what one robot sees becomes part of every
robot's map.

```
             robot1                 robot2                 robot3
  Gazebo ─► /robot1/scan ─┐   /robot2/scan ─┐   /robot3/scan ─┐
            slam_toolbox  │   slam_toolbox  │   slam_toolbox  │
            /robot1/map ──┼── /robot2/map ──┼── /robot3/map ──┤
                          ▼                 ▼                 ▼
                    ┌───────────────────────────────────────────┐
                    │ map_merger (amr_fleet) → shared /map      │
                    └───────────────────────────────────────────┘
                          │  every robot's Nav2 global costmap plans on /map
                          ▼
                    ┌───────────────────────────────────────────┐
                    │ fleet_explorer (amr_explore)              │
                    │ frontiers on /map → one per idle robot    │
                    └───────────────────────────────────────────┘
                          │ /robotN/navigate_to_pose
                          ▼
            Nav2 robot1          Nav2 robot2          Nav2 robot3
```

- **Shared map:** each robot's SLAM map is anchored in the fleet frame `map`
  at the robot's dock pose and merged into `/map`. Known space beats unknown,
  and occupied beats free, so if any robot sees a blocked aisle, every robot
  plans around it.
- **Coordinated exploration:** a frontier that one robot is heading to is
  off limits to the others (1 m claim radius), so the fleet fans out instead
  of all exploring the same aisle. Works with any number of robots,
  including one.
- **Namespacing:** everything per robot lives under `/robotN/...`, with TF
  frames prefixed `robotN/` on one shared `/tf`
  (`map → robotN/map → robotN/odom → robotN/base_footprint`).

## 🧮 Extended Kalman Filters

The Kalman filter is the optimal estimator for **linear** systems with
Gaussian noise. A robot is not linear: its position update contains
`cos θ` and `sin θ`, and a LiDAR measures range and bearing (`√`, `atan2`).
The **Extended Kalman Filter (EKF)** relaxes the linearity assumption by
linearizing: at every step it takes a first-order Taylor expansion of the
motion and measurement models around the current estimate, and uses those
Jacobians where the Kalman filter uses its matrices:

```
predict   x̂ ← f(x̂, u)                 P ← F P Fᵀ + Q        F = ∂f/∂x at x̂
update    y = z − h(x̂)                S = H P Hᵀ + R       H = ∂h/∂x at x̂
          K = P Hᵀ S⁻¹    x̂ ← x̂ + K y    P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ
```

It is flexible and efficient, which makes it the classic choice for
nonlinear state estimation. Its weakness is that same linearization: when
the estimate is off, the Jacobians are evaluated at the wrong point, and
the filter can become overconfident, so its covariance shrinks while its
error does not. This project therefore measures each EKF's error against
ground truth, along with its **NEES** (normalized estimation error squared,
`eᵀ P⁻¹ e`). For a consistent 3-state estimate the mean NEES is about 3.
Much larger means overconfident; much smaller means too cautious.

Both filters are written from scratch in [`amr_ekf`](src/amr_ekf), in
plain numpy with no ROS in the math:

| | **EKF odometry** ([`ekf_odom_core.py`](src/amr_ekf/amr_ekf/ekf_odom_core.py)) | **EKF-SLAM** ([`ekf_slam_core.py`](src/amr_ekf/amr_ekf/ekf_slam_core.py)) |
|---|---|---|
| State | `[x, y, θ, v, ω]` | `[x, y, θ, m1x, m1y, m2x, m2y, …]`, robot pose + every landmark, full joint covariance |
| Prediction | constant-velocity unicycle; Jacobian F | odometry increment `(dx, dy, dθ)`; Jacobians G (pose) and V (noise) |
| Updates | track odometry `(v, ω)` and IMU gyro `ω` | range & bearing to landmarks; Jacobian H |
| Data association | – | nearest landmark by Mahalanobis distance, χ² gate (99%); a new landmark needs 3 consistent sightings |
| Output | `/robotN/odom` + TF `robotN/odom → robotN/base_footprint` (replaces the drive's odometry for SLAM and Nav2) | `/robotN/ekf_slam/pose`, `/path`, `/landmarks` (runs alongside slam_toolbox, which stays the map Nav2 plans on) |

**Why fuse the gyro:** track odometry comes from belt speeds, so it is
wrong whenever the tracks slip. The gyro measures the body's real rotation,
and its smaller variance lets it dominate the heading.

**Landmarks:** EKF-SLAM needs point landmarks it can recognize again. The
warehouse has ten 0.5 m support columns, which
[`landmarks.py`](src/amr_ekf/amr_ekf/landmarks.py) finds in each scan: a
short run of points standing in front of its surroundings, on an arc of the
column's radius (free circle fit to classify, known-radius Gauss–Newton fit
for the centre). The columns are deliberately wider than a robot: in
synthetic scans a 0.3 m column and a robot body were indistinguishable
(43/50 false positives). With 0.5 m columns and a minimum visible arc wider
than the robot's diagonal there were 0 false positives on robots, pallets
and walls, and columns were found with ~5 mm centre error out to 4 m.

### Results

[`evaluator_node`](src/amr_ekf/amr_ekf/evaluator_node.py) compares every
estimator with Gazebo's ground truth in the robot's SLAM frame. One robot,
headless, 5 minutes of autonomous exploration (298 samples):

| Estimator | Position RMSE | Position max | Heading RMSE | Mean NEES |
|---|---|---|---|---|
| Drive odometry (raw, belt speeds) | 5.13 m | 9.97 m | 47.1° | – |
| **EKF odometry** (tracks + gyro) | **0.089 m** | 0.172 m | 0.48° | 0.66 |
| **EKF-SLAM** (columns) | **0.021 m** | 0.050 m | 0.27° | 2.75 |
| slam_toolbox (scan matching) | 0.019 m | 0.060 m | 0.31° | – |

- The raw drive odometry's heading was off by 37° after 50 s: Gazebo's
  tracked-vehicle odometry does not follow the MPPI controller's rapidly
  changing turn commands. Fusing the gyro brings the error down about 60×.
- EKF-SLAM matches slam_toolbox's accuracy while mapping only ten points,
  and its NEES of 2.75 is close to the ideal 3: in this run its covariance
  matched its real error.
- **Open issue:** in this run EKF-SLAM mapped 12 landmarks for 10 columns.
  Two are either duplicates or false detections. A duplicate is the classic
  EKF-SLAM failure: if the pose drifts while no column is in view, a column
  seen again can fall outside the association gate and be added as new. This
  is being investigated.
- The measurement noise was also set too cautiously (mean NIS 0.01–0.03,
  where ~2 is consistent), so the column updates were under-weighted. It
  has since been tightened from 5 cm / 2° to 3 cm / 1°.

In the simulated unit test (two laps around six landmarks, 5% turn slip),
EKF-SLAM ends 1–4 cm from the truth while dead reckoning drifts 0.7–1.0 m
(five random seeds).

In RViz each robot shows its EKF-SLAM columns with 3σ uncertainty ellipses,
and its EKF-SLAM path. The evaluator logs its table every 15 s. Add
`ekf_csv_dir:=/some/dir` to write every sample to CSV for plotting.

## 🚙 The robot: Waveshare UGV Beast PT

The model is built from the manufacturer's STEP CAD model: two 44.5 mm
tracks 143.9 mm apart with a 125 mm ground contact, 232 × 197 mm overall,
252 mm to the top of the pan-tilt camera. The visual is the CAD model itself
([`ugv_beast.glb`](src/amr_description/meshes/ugv_beast.glb)).

- **Drive:** Gazebo's `TrackedVehicle` + `TrackController` systems (skid
  steering). Tracks scrub when turning, so the robot turns at 0.89× the
  ideal rate. As real skid-steer firmware does, the drive uses a calibrated
  *effective* track separation (0.1439 / 0.89 m). For steady turns,
  commanded, true and odometry turn rates then agree within ~1–2%. Under
  Nav2's rapidly changing commands the drive's own odometry still drifts
  badly (see [EKF results](#-extended-kalman-filters)), which is what the
  EKF odometry fixes.
- **Sensors:** a 360° 2D LiDAR (12 m, 10 Hz) on the deck and an IMU with
  gyro noise (σ = 0.01 rad/s).

## 📦 Stack

| Component              | Package                                  |
|------------------------|------------------------------------------|
| SLAM (per robot)       | slam_toolbox (online async)              |
| Navigation (per robot) | Nav2, MPPI controller, NavFn planner     |
| Fleet map server       | amr_fleet (`map_merger`)                 |
| Fleet exploration      | amr_explore (`fleet_explorer`)           |
| EKF odometry + EKF-SLAM | amr_ekf (`ekf_odom`, `ekf_slam`, `ekf_evaluator`) |
| Simulation             | Gazebo Harmonic (gz-sim 8)               |
| Visualization          | RViz2                                    |

## 🚀 Quick Start

```bash
# 1. Clone
git clone https://github.com/YOUR_USERNAME/ros2_slam_nav2_amr.git
cd ros2_slam_nav2_amr

# 2. Install dependencies
sudo apt install ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-ros-gzharmonic-sim ros-humble-ros-gzharmonic-bridge \
  ros-humble-slam-toolbox ros-humble-nav2-bringup python3-numpy

# 3. Build
source /opt/ros/humble/setup.bash  # fish: bass source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash          # fish: bass source install/setup.bash
                                   # (needed in every new terminal)

# 4. Launch the fleet: Gazebo, 3 robots with SLAM + Nav2, map merging,
#    exploration and RViz
ros2 launch amr_bringup bringup.launch.py
```

The robots start 10 s apart (bringing several Nav2 stacks up at once
overloads DDS discovery), so the full fleet is up after about 40 s. Then each
robot drives to its own frontier, and the fleet map in RViz grows as they
explore.

### Launch options

| Goal | Command |
|---|---|
| Fewer robots | `ros2 launch amr_bringup bringup.launch.py num_robots:=1` |
| Send goals yourself | `... explore:=false`, then RViz **2D Goal Pose** (sends to robot1) |
| Lighter on CPU (no Gazebo window) | `... headless:=true` |
| No RViz | `... rviz:=false` |
| Raw drive odometry instead of the EKF | `... ekf_odom:=false` |
| Without EKF-SLAM / its evaluator | `... ekf_slam:=false ekf_eval:=false` |
| Save pose errors to CSV | `... ekf_csv_dir:=$HOME/ekf_logs` |
| Old 5 × 5 m world (no columns) | `... world:=amr_world.world num_robots:=2 spawn_poses:="-1.5,-1.5,0; -1.5,1.5,0"` |

Goal to a specific robot from the terminal:

```bash
ros2 topic pub --once /robot2/goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 4.5, y: 1.0}, orientation: {w: 1.0}}}"
```

### Try the map sharing

Launch with `explore:=false`, drop a box in an aisle in front of robot1 with
Gazebo's shape tool, and let robot1 scan it. Then send robot2 a goal through
that aisle: robot2's plan goes around the box, although robot2 never saw it.

### Checks

```bash
ros2 topic hz /robot1/scan          # each LiDAR: ~10 Hz
ros2 topic echo /map --field info   # the merged fleet map
ros2 node list | grep robot2        # each robot's own slam_toolbox + Nav2
ros2 run tf2_tools view_frames      # the whole fleet TF tree as a PDF
```

## ⚡ Performance notes

- **CPU:** three robots, each with a GPU LiDAR, SLAM and an MPPI controller,
  are heavy for one machine. In the demo recording Gazebo ran at about
  10–12% of real time, so the robots move slowly in wall-clock time.
  The exploration timeouts use simulated time, so a slow simulation does not
  cancel goals. For a faster demo use `headless:=true` or `num_robots:=2`.
- **DDS:** on Humble's default Fast DDS, a robot's Nav2 can occasionally
  stall half-configured at start-up (`failed to send response to
  .../change_state`). The staggered start avoids it; Cyclone DDS removes it:
  ```bash
  sudo apt install ros-humble-rmw-cyclonedds-cpp
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp    # fish: set -Ux RMW_IMPLEMENTATION rmw_cyclonedds_cpp
  ```
- **Several simulations on one machine:** Gazebo's transport ignores
  `ROS_DOMAIN_ID`, so the launch files set `GZ_PARTITION` from it. Give each
  simulation its own `ROS_DOMAIN_ID`, or the robots of one will receive the
  commands of the other.

### 🌐 Simulator variants

`ros-humble-ros-gzharmonic-sim`/`-bridge` are the Gazebo-Harmonic-targeted
builds of `ros_gz_sim`/`ros_gz_bridge` — use these if Harmonic (`gz-sim8`) is
already on your machine (e.g. installed for another project). If your system
has no other Gazebo installed, the plain `ros-humble-ros-gz-sim` /
`ros-humble-ros-gz-bridge` packages (which target Gazebo Fortress) work too;
either way the ROS package names used in the launch files
(`ros_gz_sim`, `ros_gz_bridge`) stay the same.

## 🧪 Tests

The map merging, frontier assignment and EKF logic have unit tests that need
no simulator (23 tests). The EKF tests check every Jacobian against
numerical differentiation, check that both filters beat dead reckoning, and
check that the column detector rejects robots, pallets and walls:

```bash
colcon test --packages-select amr_fleet amr_explore amr_ekf
colcon test-result --verbose
```

If pytest fails to start with `No module named '_pytest.scope'`, a pytest
plugin from a pip-installed package in `~/.local` is clashing with the
system pytest: prefix the test command with `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`.

## 🐳 Docker

```bash
docker build -t ros2_amr -f docker/Dockerfile .
docker run -it --rm \
  --env DISPLAY=$DISPLAY \
  --volume /tmp/.X11-unix:/tmp/.X11-unix \
  ros2_amr bash
```

The image installs Gazebo Harmonic from the OSRF apt repository.

## 📊 Evaluate SLAM Accuracy (evo)

The built-in `ekf_evaluator` (see [Results](#results)) already scores every
estimator against ground truth. For trajectory plots with evo:

```bash
pip install evo
# Record one robot's odometry and the TF tree
ros2 bag record /robot1/odom /tf /tf_static -o slam_bag

# Evaluate with evo
evo_traj bag slam_bag.db3 /robot1/odom --plot
```

## ✅ Status

Verified on ROS 2 Humble + Gazebo Harmonic:
- `colcon build` succeeds across all 8 packages; the 23 unit tests pass
- Gazebo spawns the UGV Beast fleet with tracked drive, LiDAR and IMU;
  each robot gets its own namespaced SLAM and Nav2
- Turn calibration: commanded, true and odometry turn rates agree within
  ~1–2% (single-robot test against Gazebo's ground truth)
- In a headless 3-robot run, the robots explored on their own and the merged
  fleet map grew about tenfold in 4 minutes
- EKF odometry and EKF-SLAM run in the simulation and were scored against
  ground truth in a 5-minute single-robot run ([results](#results))

Not yet verified: a long three-robot run with the latest fixes (turn
calibration, simulated-time goal timeouts, EKF odometry) that maps the whole
warehouse. EKF-SLAM's extra landmarks (12 mapped for 10 columns) are an open
issue.
Earlier runs, before the turn calibration, produced rotated robot maps.
No trajectory-accuracy numbers (ATE/RPE) have been benchmarked yet.

## 📁 Package Structure

```
src/
├── amr_description/    # UGV Beast URDF (tracks, LiDAR, IMU), CAD mesh, RViz fleet view
├── amr_gazebo/         # Gazebo Harmonic worlds (warehouse with columns, 5x5 arena), sim launch
├── amr_slam/           # slam_toolbox config + per-robot launch
├── amr_navigation/     # Nav2 params (shared by all robots) + per-robot launch
├── amr_fleet/          # map_merger: robot maps -> shared fleet /map
├── amr_explore/        # fleet_explorer: assigns each robot its own frontier
├── amr_ekf/            # EKF odometry, landmark EKF-SLAM, ground-truth evaluator
└── amr_bringup/        # bringup.launch.py (fleet), robot.launch.py (one robot)
```
