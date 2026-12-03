<div align="center">

<img src="report/tiet_logo.png" alt="Thapar Institute of Engineering and Technology" width="110" />

# Multi-Drone Swarm System for Indoor Exploration in GPS-Denied Environments

**Three-UAV collaborative mapping, frontier exploration, and no-overlap task allocation in GPS-denied indoor environments**

[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic_8.15-FF6600?style=for-the-badge&logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![PX4](https://img.shields.io/badge/PX4-v1.16_SITL-00A4EF?style=for-the-badge)](https://px4.io/)
[![Tests](https://img.shields.io/badge/Unit_Tests-14%2F14_Passing-16A34A?style=for-the-badge)](#unit-tests)
[![Coverage](https://img.shields.io/badge/Peak_Coverage-99.14%25-0F766E?style=for-the-badge)](#metrics--validation)

**Team (CPG No: 35 · TIET Patiala):** Sujal Mallick · Jivitesh Bansal · Ketanpreet Singh · Abhishek Jambla  
**Mentor:** Mrs. Anju Bala (Professor & Associate Head, CSED)

</div>

---

## 📌 Project Overview

In GPS-denied indoor environments (underground facilities, warehouses, collapsed buildings) satellite
positioning is unavailable and a single drone is slow, battery-limited and a single point of failure.
This project runs a **three-UAV swarm** end to end on simulated physics and sensors:

- **Physics & sensors (Gazebo Harmonic):** three quadrotors fly on real rotor dynamics
  (`MulticopterMotorModel` per propeller + `MulticopterVelocityControl`) inside a walled 24 m × 20 m
  arena. Each carries a forward RealSense-like depth camera, an RGB camera, a BMI055-class IMU
  (200 Hz, noise + bias) and 30 Hz odometry.
- **Per-drone perception (`coordination/depth_mapper.py`):** turns each drone's own depth images into a
  log-odds local occupancy grid `/{drone_i}/map`. Teammates in view and the drone's own propellers
  (returns closer than 0.35 m) are not written as obstacles.
- **Map merging (`coordination/map_merger.py`):** conservative fusion of the three local maps into
  `/global_map` at 2 Hz, plus live coverage and overlap metrics.
- **Swarm task allocation (`coordination/task_allocator.py`):** Algorithm 1, greedy no-overlap frontier
  assignment with 2.0 m exclusion zones and coordinated (discounted) information gain.
- **Flight control (`coordination/flight_controller.py`):** A* path planning on the fused map, pure-pursuit
  velocity commands and inter-drone separation, sent to Gazebo as `/{drone_i}/cmd_vel`.
- **One-window mission view (`coordination/gz_overlay.py`):** the swarm's merged map, frontiers,
  exclusion zones, paths and mission gauges are drawn inside the Gazebo window next to the drones.

---

## 🏗️ Architecture

```text
┌──────────────────────────── GAZEBO HARMONIC ────────────────────────────┐
│ simple_world.sdf (DART) · 3 × quadrotor_px4.sdf (rotor physics, sensors)  │
└──────────────┬──────────────────────────────────────────────▲───────────┘
   clock, odometry, pose, IMU, depth                /{ns}/cmd_vel, /{ns}/enable
┌──────────────▼──────── ros_gz_bridge + clock_relay ──────────┴───────────┐
└──────────────┬──────────────────────────────────────────────▲───────────┘
┌──────────────▼──────────────── ROS 2 JAZZY ───────────────────┴───────────┐
│ per drone:  depth_mapper ──/{ns}/map──┐          flight_controller (A*)  │
│                                       ▼                    ▲             │
│ swarm:      map_merger ──/global_map──► task_allocator ──/{ns}/cmd_pose  │
│             gz_overlay ──► Gazebo GUI markers    (swarm_sim_bridge ──► RViz2) │
└───────────────────────────────────────────────────────────────────────────┘
```

### Topics

| Topic | Type | Rate |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` (relayed from Gazebo) | 100 Hz |
| `/{drone_i}/odom` | `nav_msgs/Odometry` (world frame) | 30 Hz |
| `/{drone_i}/ground_truth_pose` | `geometry_msgs/PoseStamped` | 30 Hz |
| `/{drone_i}/imu` | `sensor_msgs/Imu` | 200 Hz |
| `/{drone_i}/depth/image` | `sensor_msgs/Image` (32FC1, 0.1–20 m) | 10 Hz `realtime` / 30 Hz `full` |
| `/{drone_i}/camera/image` | `sensor_msgs/Image` (640×480, only with `rgb_bridge:=true`) | 30 Hz |
| `/{drone_i}/map` | `nav_msgs/OccupancyGrid` (200×200, 0.2 m, origin −20, −20) | 2 Hz |
| `/{drone_i}/cmd_pose` | `geometry_msgs/PoseStamped` (z = 1.5 m) | 1 Hz |
| `/{drone_i}/cmd_vel`, `/{drone_i}/enable` | `geometry_msgs/Twist`, `std_msgs/Bool` | 20 Hz |
| `/{drone_i}/plan` | `nav_msgs/Path` | 1 Hz |
| `/global_map` | `nav_msgs/OccupancyGrid` (latched) | 2 Hz |
| `/swarm/metrics/coverage_pct`, `/swarm/metrics/overlap_rate` | `std_msgs/Float32` | 2 Hz |
| `/swarm/markers/{frontiers,locked_regions,drones,trails,environment}` | `visualization_msgs/MarkerArray` | — |

---

## ⚡ Algorithms

All formulas live in `coordination/algorithms.py` (pure numpy) and are unit-tested directly.

### 1. Conservative map merging

$$M_{\text{global}}(c) = \begin{cases}
100 & \text{if } \exists i : M_i(c) \ge 65 \quad \text{(obstacle priority)} \\
0 & \text{if every drone that observed } c \text{ reports } 0 \\
-1 & \text{otherwise}
\end{cases}$$

### 2. Algorithm 1: greedy no-overlap frontier assignment

1. Frontier cells: free cells with an unknown 8-neighbour, $F = \{c \mid M(c)=0 \wedge \exists n \in N_8(c): M(n)=-1\}$,
   excluding cells within 0.4 m of a mapped obstacle or outside the operating area.
2. Group them into 8-connected clusters (≥ 5 cells). Each cluster's target is the frontier cell closest to
   its centroid, so goals are always known-free cells.
3. Utility $U(f) = \alpha \cdot \text{IG}(f) \cdot \text{discount}(f) - \beta \cdot \lVert p_i - f \rVert$, where IG is
   the frontier length in metres. The discount is $\prod_k \min(1, d_k / r_s)$ over teammate positions and
   targets (sensor radius $r_s = 5$ m): space a teammate will sense anyway is worth less. This is the
   coordination idea of Burgard et al. (IEEE T-RO 2005), and it spreads the drones out.
   In addition, the remaining **unknown space is partitioned with k-means**, one region per drone
   (seeded at each drone's target; Solanas & García, IROS 2004). A frontier in a teammate's region keeps
   only 15 % of its gain, so each drone explores its own part of the room and helps elsewhere only once
   its region is exhausted. This is what keeps drones from flying through each other's mapped space.
4. Reject $f$ if it lies within $r_{\text{lock}} = 2.0$ m of another drone or of another drone's locked region.
5. Assign the best (drone, frontier) pair, lock a disc of radius $r_{\text{lock}}$ around it, and repeat.
6. Keep a target for at least 5 s and while it still borders unknown space. Release the lock on arrival
   ($\le 0.8$ m) or after 20 s without progress, which blacklists the target as unreachable.
7. When no frontier is left, log **EXPLORATION COMPLETE**. The drones hold position.

### 3. Path planning & control

A* on the fused map, with occupied cells inflated by 0.5 m and unknown cells traversable at double cost,
followed by line-of-sight smoothing. The controller does pure pursuit at ≤ 0.8 m/s, yaws towards the
direction of travel (so the forward depth camera sees where the drone flies), adds repulsion inside 1.5 m
of another drone, and holds position if no `cmd_pose` arrives for 2 s. Inside that 1.5 m safety radius
the velocity component towards the teammate is removed before the repulsion is added, so two drones can
never keep closing on each other (`separation_velocity` in `algorithms.py`).

### 4. Metrics

- **Coverage:** known cells inside the arena bounds ÷ arena cells × 100 %.
- **Overlap rate:** explored cells observed by ≥ 2 drones ÷ explored cells × 100 %.
- **ATE RMSE** (offline, `validation/validate.py`): $\sqrt{\tfrac{1}{N}\sum \lVert p^{gt}_i - p^{est}_i \rVert^2}$.

---

## 🚀 Running the simulation

**Requirements:** Ubuntu 24.04 (native or WSL2) with ROS 2 Jazzy and `ros-jazzy-ros-gz`. RViz2 is optional.

**Windows (runs inside WSL2 Ubuntu):**
```powershell
.\run_single_window.ps1
```

**Linux / WSL shell:**
```bash
./run_single_window.sh
```

This opens **one Gazebo window**. The drones arm, climb to 1.5 m and start exploring. Coverage
typically passes 90 % in about 40 s of simulated time, and the allocator then reports EXPLORATION COMPLETE.

Optional arguments (they also work with `run_gazebo_swarm.ps1` / `.sh`):

| Argument | Effect |
|---|---|
| `rviz:=true` | also open RViz2 (raw maps, TF, topics) |
| `headless:=true rviz:=true` | no Gazebo window, RViz2 only |
| `sensor_profile:=full` | 320×240 depth at 30 Hz (for GPU machines) |
| `rgb_bridge:=true` | publish the 640×480 RGB cameras to ROS |
| `flight_stack:=px4` | one PX4 SITL instance + MAVROS per drone (see below) |
| `localization:=vslam` | RTAB-Map visual odometry replaces ground truth (see below) |
| `vslam_drones:=drone_1` | run VSLAM on a subset of drones (laptop CPU budget) |
| `mapping_range:=5.0` | max depth range written into the maps (default 8 m; shorter = less overlap, slower coverage) |
| `strict_regions:=true` | a drone never explores a teammate's k-means region |

### PX4 SITL + MAVROS (`flight_stack:=px4`)

One-time setup (asks for your sudo password once), then build PX4:
```bash
bash simulation/scripts/install_px4_mavros_deps.sh
```
```bash
cd ~/PX4-Autopilot && make px4_sitl
```

With `flight_stack:=px4` every drone gets its own **PX4 v1.16 SITL** instance (`MAV_SYS_ID` 1–3,
MAVLink UDP 14540–14542) that attaches to the spawned Gazebo model and drives its four motor models.
A **MAVROS** node runs per drone under `/{ns}/mavros`. The swarm flight controller streams world-frame
velocity setpoints, switches PX4 to OFFBOARD and arms it. PX4's **EKF2 runs GPS-denied**: no GNSS sensor
exists, GNSS fusion is off, and position, height and yaw come from external vision (ground-truth odometry,
or VSLAM with `localization:=vslam`). All PX4 parameters, including the mixer geometry of our airframe,
are in [simulation/config/px4_params.yaml](simulation/config/px4_params.yaml).

### Visual SLAM (`localization:=vslam`)

Each selected drone's depth camera becomes an RGB-D camera, and **RTAB-Map `rgbd_odometry`** tracks
features on the textured walls, pillars and floor. `coordination/vslam_bridge.py` maps the visual
odometry into the shared world frame (known take-off pads) and publishes it as `/{ns}/odom`, so mapping,
planning and allocation run on the **VSLAM estimate instead of ground truth**. With PX4 it also feeds
EKF2 through `/{ns}/mavros/vision_pose/pose`. The live error against Gazebo ground truth is published
on `/{ns}/vslam/position_error` (evaluation only). The arena textures come from
`simulation/worlds/generate_arena.py`. On a laptop, run VSLAM on one drone (`vslam_drones:=drone_1`).

### What you see in the Gazebo window

| Element | Meaning |
|---|---|
| Blue / amber / violet drones | drone_1 / drone_2 / drone_3. Body, battery stripe and front propellers in the drone's colour (front = direction of flight, green LED), with a halo ring, heading line and altitude stem |
| Blue / amber / violet floor tiles | free space mapped by that drone (map merging) |
| White floor tiles | space mapped by 2 or more drones (overlap) |
| Red floor tiles | obstacles detected by the depth cameras |
| Gold spheres | frontiers: boundary between explored and unexplored space |
| Coloured rings | 2 m Algorithm 1 exclusion zone around each drone's target |
| Coloured lines | planned A* path and flown trail of each drone |
| Coloured diamonds on the floor | centre of each drone's k-means region of the remaining unknown space |
| Bars above the north wall | coverage (green) and overlap (orange), full length = 100 % |

### Unit tests
```bash
python3 coordination/test_swarm_coordination.py
```

### Metrics & validation

**Verified Headless Gazebo Harmonic 8.15 Run (`85.7 s`, 164 samples, `simple_world.sdf`):**
- **Coverage:** `50%` at `12.5 s` · `80%` at `21.5 s` · `90%` at `28.5 s` · **99.14% peak** (`99.12%` settled)
- **Inter-Drone Safety:** Minimum horizontal separation `3.54 m` (strictly above `1.50 m` separation radius, **0 collisions**)
- **Overlap Rate:** `34.29%` at `90%` coverage · `44.68%` mean · `57.84%` after arena saturation
- **Path Lengths:** `drone_1` `27.17 m` · `drone_2` `23.65 m` · `drone_3` `26.05 m` (total `76.87 m`)

<div align="center">
  <img src="CAPSTONE%20Document/figures/exp_coverage_overlap.png" alt="Coverage, Overlap, and Separation" width="49%" />
  <img src="CAPSTONE%20Document/figures/exp_trajectories.png" alt="Recorded 2D Swarm Trajectories" width="44%" />
</div>

The live metrics (`/swarm/metrics/coverage_pct`, `/swarm/metrics/overlap_rate`, RTF) are measured directly from ROS 2 topics. The offline scripts below (`validation/parse_rosbag.py` and `validation/validate.py`) are **placeholders** with synthetic trajectories/curves (see [mdFiles/evaluation.md](mdFiles/evaluation.md)).
```bash
python3 validation/parse_rosbag.py --name <path_to_bag>
```
```bash
python3 validation/validate.py --dir validation/output
```

### Known limitations
- **Speed on a laptop:** under WSL2 the full stack runs at about 0.6–0.75× real time, limited by
  software rendering of the depth cameras. All nodes use simulation time, so behaviour is unchanged and
  only wall-clock speed is affected. A native Linux host with an NVIDIA GPU (see `docker/sim`) is
  expected to run in real time, but this has not been measured yet.
- **Overlap** (cells seen by ≥ 2 drones ÷ explored cells), measured headless:

  | Configuration | Overlap at ~82 % coverage | Overlap at ≥ 90 % | Time to 90 % (sim) |
  |---|---|---|---|
  | before partitioning, 8 m | – | ~42 % | ~36 s |
  | partitioning, 8 m | ~27 % | ~37–47 % | ~32–35 s |
  | partitioning + strict regions, 5 m | ~23 % | ~43 % | ~56 s |

  Fanned headings keep take-off overlap near 2 %, and partitioning keeps it around 20–25 % during the main
  exploration. The final sweep for the last scattered pockets of unknown space pushes it above 40 %, so
  the 15 % target is **not** met with this metric.
- **PX4 SITL** (`flight_stack:=px4`) was flown headless: all three PX4 instances armed in OFFBOARD with
  GPS-denied EKF2 (vision only), and the swarm reached 98.8 % coverage.
- **VSLAM** (`localization:=vslam`, drone_1) was flown headless: RTAB-Map visual odometry drove the drone
  through a full exploration. It is odometry without loop closure, so it drifts. ATE RMSE was 0.07 m after
  30 s, 0.28 m after 75 s and 0.56 m after 150 s (max 0.88 m), above the 0.10 m target. Full RTAB-Map
  SLAM with loop closure is the next step to bound the drift.
- **Isaac ROS VSLAM** (`vslam/`) is kept for the Jetson hardware. It needs NVIDIA's CUDA container stack
  and is not supported under WSL, so simulation uses RTAB-Map instead.

---

## 📁 Repository Structure

```text
GPS-Denied-Drone/
├── simulation/                    # Gazebo Harmonic package
│   ├── worlds/simple_world.sdf    # Walled indoor arena (single source of truth for RViz too)
│   ├── models/quadrotor_px4.sdf   # Rotor-physics quadrotor template (Gazebo or PX4 stack, depth / RGB-D)
│   ├── models/arena_textures/     # Feature-rich textures for VSLAM (from worlds/generate_arena.py)
│   ├── worlds/generate_arena.py   # Regenerates the textured arena block of simple_world.sdf
│   ├── config/px4_params.yaml     # GPS-denied EKF2 + mixer parameters for PX4 SITL
│   ├── scripts/install_px4_mavros_deps.sh  # One-time PX4 / MAVROS / RTAB-Map installer
│   ├── gui/swarm_gui.config       # Gazebo window layout and camera
│   └── launch/gazebo_swarm.launch.py  # Gazebo server + GUI + spawn + bridges + swarm stack
├── coordination/                  # ROS 2 swarm autonomy package
│   ├── algorithms.py              # Fusion, frontiers, Algorithm 1, A*, depth mapping (pure numpy)
│   ├── depth_mapper.py            # Depth camera -> local occupancy grid
│   ├── flight_controller.py       # cmd_pose -> A* path -> cmd_vel
│   ├── map_merger.py              # /global_map + coverage / overlap metrics
│   ├── task_allocator.py          # Algorithm 1 frontier assignment
│   ├── gz_overlay.py              # Swarm view drawn inside the Gazebo window
│   ├── clock_relay.py             # Gazebo clock -> ROS /clock at 100 Hz
│   ├── vslam_bridge.py            # RTAB-Map odometry -> /{ns}/odom (+ PX4 vision pose, live error)
│   ├── swarm_sim_bridge.py        # Gazebo odometry + world SDF -> RViz2 markers and TF
│   ├── test_swarm_coordination.py # Unit tests for algorithms.py
│   ├── launch/swarm_coordination.launch.py
│   └── rviz/swarm_coordination.rviz
├── CAPSTONE Document/             # Final Capstone Report (capstone final report.tex / .pdf) & guidelines
├── report/                        # Working LaTeX report drafts, audit scripts, and vector figures
├── diagrams/                      # Standalone TikZ vector diagram sources (.tex)
├── validation/                    # Offline metrics (rosbag -> CSV -> ATE / coverage plots)
├── vslam/, sim/                   # Isaac ROS VSLAM + MAVROS launch files (hardware / future work)
├── src/                           # C++ packages (PX4 control, mapping, exploration, localization)
├── docker/sim/                    # Cloud-GPU container
├── run_single_window.{sh,ps1}     # Launch: one Gazebo window with the swarm overlay
└── run_gazebo_swarm.{sh,ps1}      # Launch with any gazebo_swarm.launch.py arguments
```
