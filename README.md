# EU4M TurtleBot3 – Autonomous Lunar Rover

Autonomous maze exploration, mapping and navigation with ROS 2 Jazzy, a physical TurtleBot3 Burger, Gazebo and a browser-based mission control interface.

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E) ![Docker](https://img.shields.io/badge/Docker-WSL2-2496ED) ![Middleware](https://img.shields.io/badge/Middleware-Zenoh-blue) ![License](https://img.shields.io/badge/License-BSD-green)

**EU4M — Erasmus Mundus Master's in Mechatronic Engineering**  
University of Skövde, Sweden · VP774A Design and Development Project II · Autumn 2026

## 1. Project overview

The project develops a lunar rover analogue using a differential-drive mobile robot. Its mission is to explore an unknown maze, build an occupancy map and subsequently navigate to a target in an environment where gates may close or obstacles may appear.

The repository combines a Gazebo development environment with a distributed real-robot deployment. High-level autonomy runs on a workstation, while the Raspberry Pi manages the robot hardware and provides the shared ROS time reference. The physical robot can be operated through a web interface without manually launching each autonomy node.

### Main capabilities

- Manual mapping using keyboard teleoperation or a selected goal pose.
- Autonomous frontier-based exploration and LiDAR-based SLAM.
- Saving and loading occupancy maps in PGM/YAML format.
- Known-map localization, goal-directed navigation and obstacle-aware replanning.
- Live visualization of maps, LiDAR, robot pose and planned paths.
- Navigation feedback, battery information, mission activity and remote shutdown controls.
- Automatic Raspberry Pi startup, distributed communications and centralized ROS time.
- Configurable Gazebo maze, moving gates, additional obstacles and ground-truth data for experiments.

## 2. System architecture

```mermaid
flowchart TD
    subgraph PC[Workstation — Windows / WSL2]
        GUI[Browser GUI]
        HTTP[Static HTTP server :8000]
        HTTP -->|HTML / JavaScript| GUI
        subgraph Docker[Docker — ROS 2 Jazzy]
            RB[ROSBridge :9090]
            MM[Mission Manager]
            SLAM[SLAM Toolbox]
            EXP[Explore Lite]
            NAV[Nav2]
            LOC[Map Server + AMCL]
            ZC[Zenoh middleware]
            RB <-->|ROS topics| MM
            MM -->|Orchestration| SLAM
            MM --> EXP
            MM --> NAV
            MM --> LOC
            EXP -->|Navigation goals| NAV
            SLAM <-->|ROS graph| ZC
            LOC <-->|ROS graph| ZC
            NAV <-->|ROS graph| ZC
            MM <-->|ROS graph| ZC
        end
        GUI <-->|WebSocket| RB
    end
    subgraph Pi[Physical TurtleBot3 — Raspberry Pi]
        SD[systemd startup]
        ZR[Zenoh router :7447]
        CLK[Master ROS clock — 100 Hz]
        HW[TurtleBot3 hardware bringup]
        SD --> ZR
        SD --> CLK
        SD --> HW
        CLK -->|/clock| ZR
        HW <-->|ROS topics| ZR
        HW <-->|Sensors and actuation| DEV[OpenCR / LiDAR / IMU / Motors]
    end
    ZC <-->|Wi-Fi / Zenoh| ZR
```

The Mission Manager activates the appropriate components for each operational stage; SLAM Toolbox and AMCL are not intended to provide the global localization transform simultaneously. The HTTP server serves static files only. Robot commands and telemetry travel through ROSBridge, not through the HTTP server.

### Hardware

| Component | Platform |
|---|---|
| Mobile base | TurtleBot3 Burger, differential drive |
| Embedded computer | Raspberry Pi |
| Motor controller | OpenCR 1.0 |
| Actuators | Two DYNAMIXEL XL430 motors |
| Perception | 360-degree 2D LDS LiDAR |
| Motion sensing | Wheel encoders and IMU |
| Additional hardware | Raspberry Pi Camera Module v2 (not required by the navigation pipeline) |

### Runtime modes

| | Physical robot | Simulation |
|---|---|---|
| Platform | TurtleBot3 hardware | Gazebo |
| ROS distribution | Jazzy | Jazzy |
| Middleware | `rmw_zenoh_cpp` | `rmw_fastrtps_cpp` |
| ROS time source | Raspberry Pi `/clock` | Gazebo `/clock` |
| Package | `turtlebot_maze_real` | `turtlebot_maze_sim` |
| Operator interface | Web GUI; RViz2 for debugging | RViz2 and Gazebo |

Both modes reuse the Docker image and mounted ROS workspace. Common ROS interfaces include `/scan`, `/odom`, `/tf` and `/cmd_vel`.

## 3. Installation

### Requirements

- Windows with WSL2 (Ubuntu), Docker Desktop and WSL integration enabled, or a suitable Linux Docker environment.
- Git and Docker Compose; Python 3 on the host for the web server.
- For physical operation: a configured TurtleBot3 and a network permitting device-to-device communication.

From the WSL terminal:

```bash
git clone --branch stable-navigation --recurse-submodules https://github.com/LuisAntonio1929/TurtleBot_Rover.git
cd TurtleBot_Rover
docker compose build
```

The submodules provide Explore Lite (`m-explore-ros2`) and the SDF-to-map utility (`sdf2map`). For an existing checkout, switch to the intended branch and update the submodules:

```bash
git switch stable-navigation
git pull --ff-only
git submodule update --init --recursive
```

The host directory `ros2_ws/` is mounted at `/ros2_ws` inside the container.

### Workspace preparation

After starting the desired runtime mode (see Sections 4 and 7), enter the container and build the workspace on the first run:

```bash
cd /ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Source the workspace in every new container terminal before launching project packages. Existing symlink-installed Python scripts and configuration files normally require only a node restart after editing; new install targets, compiled code and interface changes require a workspace build. Rebuild the Docker image when system dependencies or the Dockerfile change.

## 4. Quick start — physical robot

### Step 1 — Power on the TurtleBot3

The configured Raspberry Pi automatically starts its Zenoh router, master clock and ROS 2 hardware nodes through systemd. Wait until the robot is ready and ensure it is in a clear test area.

### Step 2 — Start the workstation container

From the repository root in WSL:

```bash
./scripts/start.sh
docker compose exec ros2 bash
```

The startup script discovers `turtlebot3.local`, configures the container's Zenoh connection and checks that the robot's `/clock` is received. Its default mode is `real-peer`; `real-client` is also available for an alternative Zenoh topology.

If this is the first run, build the workspace as described in Section 3.

### Step 3 — Launch mission control (inside Docker)

```bash
source /ros2_ws/install/setup.bash
ros2 launch turtlebot_maze_real mission_bringup.launch.py enable_motion:=true enable_remote_shutdown:=true
```

This launches the Mission Manager and ROSBridge. The motion and remote shutdown flags are explicitly enabled for an authorized physical-robot session. Remote shutdown also requires working SSH access and the appropriate shutdown permissions from the environment executing the shutdown script.

### Step 4 — Start the web interface (outside Docker)

Open a separate WSL terminal at the repository root:

```bash
python3 -m http.server 8000 --bind 127.0.0.1 --directory web/robot_web_gui
```

Open **[http://localhost:8000](http://localhost:8000)** in the browser. Keep both terminals running during operation.

## 5. Mission control and operation

The Python Mission Manager coordinates ROS processes, lifecycle activation, map transitions, goal cancellation, sensor readiness and operational state. Its main workflow is:

```mermaid
flowchart LR
    A[IDLE] --> B[MAPPING]
    B --> C[STOPPED]
    C -->|Save / Load map| D[MAP_LOADED]
    D -->|Initialize pose / Navigate| E[NAVIGATION]
    E -->|Stop Navigation| D
    C -->|Resume mapping| B
    D -->|New mapping session| B
```

This diagram shows the normal workflow; error and shutdown states are managed separately.

| Stage | Web GUI operation |
|---|---|
| Mapping | Select Manual or Autonomous, then Start Mapping. Use WASD or a goal pose in manual mode; Explore Lite selects goals in autonomous mode. |
| Map storage | Stop Mapping, enter a map name and select Save Map. |
| Localization | Choose a saved map, select Load Map, then Set Robot Pose to align the estimated pose with the physical robot. |
| Navigation | After localization is ready, select Navigate and use Goal Pose to choose the destination. |
| Monitoring | Observe the live path, remaining distance, elapsed navigation time, estimated time remaining, recovery count and activity log. |
| Shutdown | Stop mapping/navigation, save required maps and confirm Shutdown Robot when available. Verify the operating system has halted before disconnecting power. |

The real-robot maps are stored by default in `ros2_ws/src/turtlebot_maze_real/maps/exploration/`. Each saved map consists of an image and a YAML metadata file.

The GUI displays navigation durations with millisecond formatting from ROS feedback. The display precision does not imply a 1 kHz feedback rate or millisecond measurement accuracy.

## 6. Autonomy and estimation algorithms

| Function | Implementation |
|---|---|
| Mapping | SLAM Toolbox: pose-graph SLAM and correlative scan matching |
| Graph optimization | Ceres Solver with Levenberg–Marquardt |
| Exploration | Explore Lite: frontier detection, breadth-first search and cost-based frontier selection |
| Physical robot global planner | Nav2 Smac Planner 2D: cost-aware A* (mapping and known-map navigation profiles) |
| Local trajectory control | Nav2 DWB: sampled velocity trajectories and weighted critics |
| Known-map localization | AMCL: adaptive particle filtering |
| Navigation coordination | Nav2 behavior trees, recovery behaviors and lifecycle management |
| Obstacle representation | Static, obstacle and inflation layers in Nav2 costmaps |
| Simulation state estimation | Extended Kalman Filter (`robot_localization`): wheel odometry and IMU |
| Mission orchestration | Python state-based coordinator |

The physical robot uses separate navigation profiles for mapping and known-map navigation. Both profiles select `SmacPlanner2D` and DWB. The simulated known-map workflow is documented with NavFn and DWB; simulation and hardware profiles need not use identical planner plugins.

### Physical robot configuration

| Parameter | Mapping | Known-map navigation |
|---|---:|---:|
| DWB maximum forward velocity | 0.10 m/s | 0.22 m/s |
| DWB maximum angular velocity | 0.65 rad/s | 1.35 rad/s |
| Controller frequency | 20 Hz | 20 Hz |
| DWB prediction horizon | 1.2 s | 0.75 s |
| XY goal tolerance | 0.10 m | 0.04 m |
| Costmap resolution | 0.03 m | 0.03 m |

These are controller configuration values, not measured performance or guaranteed actuator limits; velocity smoothing and other constraints can further limit motion. The physical SLAM profile uses a 3 cm map resolution with loop closure currently disabled for evaluation.

Configuration files: [mapping profile](ros2_ws/src/turtlebot_maze_real/config/nav2/burger_maze.yaml), [known-map profile](ros2_ws/src/turtlebot_maze_real/config/nav2/burger_maze_dynamic.yaml), [SLAM profile](ros2_ws/src/turtlebot_maze_real/config/slam_toolbox/mapper_real.yaml).

### Coordinate frames

```text
map -> odom -> base_footprint -> base_link -> sensor frames
```

SLAM Toolbox supplies `map -> odom` during mapping; AMCL supplies it during known-map navigation. In simulation the EKF provides local odometry from wheel and IMU measurements. Ground-truth odometry is reserved for evaluation, not used as an EKF input.

## 7. Simulation workflow

The simulation package provides a scalable SDF maze, configurable gates and obstacles, sensor streams, EKF estimation and reference occupancy maps.

Start simulation from WSL:

```bash
./scripts/start.sh simulation
docker compose exec ros2 bash
```

Build the workspace if necessary (Section 3). Run the following commands in separate container terminals, with the workspace sourced in each one.

### Stage A — Mapping and autonomous exploration

```bash
# Terminal 1 — Gazebo
ros2 launch turtlebot_maze_sim simulation.launch.py scale:=1.5 closed_maze:=true gates:=false obstacle:=false ground_truth:=false generate_map:=false

# Terminal 2 — Odometry covariance
ros2 run turtlebot_maze_sim odom_covariance.py

# Terminal 3 — EKF
ros2 launch turtlebot_maze_sim ekf.launch.py

# Terminal 4 — SLAM
ros2 launch turtlebot_maze_sim mapping_slam_toolbox.launch.py

# Terminal 5 — Nav2
ros2 launch turtlebot_maze_sim navigation.launch.py

# Terminal 6 — Explore Lite
ros2 launch turtlebot_maze_sim exploration.launch.py
```

Observe the simulation from another terminal:

```bash
rviz2 -d /ros2_ws/src/turtlebot_maze_sim/rviz/turtlebot_explore.rviz
```

After exploration, save the map (choose a new filename if preserving an existing map):

```bash
ros2 run nav2_map_server map_saver_cli -f /ros2_ws/src/turtlebot_maze_sim/maps/exploration/maze_ekf --ros-args -p use_sim_time:=true
```

### Stage B — Navigation with a known map

Stop the previous simulation stack before starting this stage. Relaunch Gazebo with the same geometry, optionally enabling `gates:=true`, `obstacle:=true` or `ground_truth:=true` for the desired experiment. Restart the odometry covariance and EKF nodes using the commands in Stage A; do not launch SLAM Toolbox or Explore Lite.

```bash
# Terminal 4 — Map Server and AMCL
ros2 launch turtlebot_maze_sim localization_dynamic.launch.py \
  map:=/ros2_ws/src/turtlebot_maze_sim/maps/ground_truth/maze_gt.yaml \
  params_file:=/ros2_ws/src/turtlebot_maze_sim/config/nav2/burger_maze_dynamic.yaml \
  use_sim_time:=true autostart:=true

# Terminal 5 — Navigation
ros2 launch nav2_bringup navigation_launch.py \
  params_file:=/ros2_ws/src/turtlebot_maze_sim/config/nav2/burger_maze_dynamic.yaml \
  use_sim_time:=true autostart:=true use_composition:=False
```

Open RViz2, initialize the robot pose if necessary and select a Nav2 goal. The reference map above can be replaced with `maps/exploration/maze_ekf.yaml` using its full workspace path. Ensure the map and initial pose match the simulated environment.

The moving gates and additional obstacle are independently configurable. Gate-specific waiting strategies and time-optimal routing remain evaluation topics; the available costmap replanning should not be interpreted as a guarantee of safe gate traversal.

## 8. Raspberry Pi startup and distributed ROS time

The physical deployment uses three systemd services:

| Service | Responsibility |
|---|---|
| `zenoh-router.service` | Start the robot's Zenoh router on TCP 7447 |
| `turtlebot3-clock.service` | Publish the master ROS clock at a nominal 100 Hz |
| `turtlebot3-ros2.service` | Launch the TurtleBot3 hardware nodes |

The master clock was introduced to address timestamp inconsistencies between the embedded robot and workstation, which affected TF and sensor alignment. Relevant ROS nodes use `use_sim_time: true` to consume the shared `/clock` source even when operating physical hardware. In this deployment, the clock is generated by the robot rather than a simulator.

```text
Raspberry Pi master /clock (100 Hz)
           |
           +--> Robot hardware nodes
           |
           +--> Zenoh --> Workstation ROS nodes
```

The publication period is nominally 10 ms; synchronization accuracy also depends on transport latency and clock availability. A single authoritative `/clock` publisher is required for each operating mode. Safety timeouts should remain independent of a stalled ROS clock.

| Communication parameter | Value |
|---|---|
| Robot hostname | `turtlebot3.local` |
| ROS domain | `30` |
| Physical middleware | `rmw_zenoh_cpp` |
| Robot Zenoh endpoint | TCP 7447 |
| Workstation ROSBridge | `127.0.0.1:9090` via Docker port mapping |
| Web interface | `127.0.0.1:8000` |

The Pi configuration uses `/etc/systemd/system/`, `/home/ubuntu/bin/` and `/home/ubuntu/.config/turtlebot3/ros2_env.sh`. The companion [Raspberry Pi startup and clock synchronization guide](docs/turtlebot3_raspberry_pi_startup_clock_sync_readme.md) describes the service layout and maintenance procedure. The exact clock publisher executable and service definitions must match the installed robot configuration.

## 9. Repository structure

```text
TurtleBot_Rover/
├── compose.yaml
├── docker/
│   └── Dockerfile
├── scripts/
│   └── start.sh
├── docs/
├── ros2_ws/
│   ├── config/                 # Shared RViz and Zenoh configuration
│   └── src/
│       ├── turtlebot_maze_real/ # Physical robot autonomy and mission control
│       ├── turtlebot_maze_sim/  # Gazebo models, worlds and autonomy experiments
│       ├── m-explore-ros2/      # Exploration submodule
│       └── sdf2map/            # Ground-truth map generation submodule
├── web/
│   └── robot_web_gui/          # HTML and JavaScript operator interface
└── README.md
```

Key entry points: [startup script](scripts/start.sh), [mission launch](ros2_ws/src/turtlebot_maze_real/launch/mission_bringup.launch.py), [Mission Manager](ros2_ws/src/turtlebot_maze_real/scripts/mission_manager.py), [web interface](web/robot_web_gui/).

## 10. Verification and troubleshooting

Run ROS commands inside the configured container unless stated otherwise.

| Symptom | Check |
|---|---|
| Robot not discovered | From WSL: `ping -c 1 turtlebot3.local`; verify the LAN permits communication. |
| Zenoh unreachable | From WSL: `nc -vz turtlebot3.local 7447`; check the Pi router service. |
| ROS topics missing | `echo $RMW_IMPLEMENTATION`, `echo $ROS_DOMAIN_ID`, `ros2 topic list --no-daemon` |
| Clock or TF errors | `ros2 topic info /clock --verbose`, `ros2 topic hz /clock`, `ros2 run tf2_ros tf2_echo odom base_footprint` |
| Hardware data missing | `ros2 topic hz /scan`, `ros2 topic hz /odom` |
| Web interface not connected | Check Mission Manager, ROSBridge and port 9090; confirm the HTTP server is running on port 8000. |
| Old web interface after editing | Force reload with `Ctrl+Shift+R`. |
| Shutdown unavailable | Stop active missions, verify stationary robot and SSH authorization, and inspect Mission Activity. |

For Raspberry Pi service diagnostics, connect via SSH and inspect `systemctl status` and `journalctl -u` for the three services. RViz2 remains available for sensor and transform debugging:

```bash
rviz2 -d /ros2_ws/config/rviz/turtlebot3.rviz
```

## 11. Scope, validation and safety

The physical deployment integrates mapping, exploration, localization, navigation and web-based mission supervision. The simulator additionally supports controlled experiments with reference maps and changing maze geometry.

Quantitative evaluation of localization accuracy, navigation success, exploration coverage, traversal time and communication latency can be performed using repeated trials and the available simulation reference data. No unreported numerical results are claimed here.

This is an experimental academic platform, not a certified safety system. Collision monitoring, stopping distance, behavior under communication or clock loss, and navigation around moving gates require scenario-specific validation. Operate under supervision, keep physical access to power and avoid concurrent motion controllers. Use a trusted network, keep the web/ROSBridge endpoints local and configure SSH credentials outside version-controlled source files.

## 12. Contributors

- Agahan Yuldashev
- Al Faiz
- Luis Antonio
- Ulrich Jordan
- Ikram

## License

BSD License, as stated in the original project documentation. See package-specific license files for details.
