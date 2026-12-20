# ROS 2 Lyrical Luth Modular Quadcopter Simulation

A modular **ROS 2 Lyrical Luth + Modern Gazebo Sim (`gz-sim 10`)** quadcopter workspace with **4 rigid, GPU-optimized worlds**, a **decoupled PyQt5 Ground Control Station (GCS)**, and **3 drop-in interchangeable flight controllers** written in **Python (`rclpy`)**, **C++20 (`rclcpp`)**, and **Rust (`rclrs`)**.

> The original working monolithic baseline is preserved intact on branch [`backup/working-monolith-v1`](https://github.com/Krishsolders/quadcopter-ros2-lyrical-modular/tree/backup/working-monolith-v1).

---

## Architecture (4 Independent Packages)

```text
~/ros2_ws/src/
├── drone_description/       # URDF, STL meshes, 4 rigid SDF worlds, ros_gz_bridge, decoupled PyQt5 GCS UI
├── drone_controller_py/     # Standalone Python (rclpy) 50 Hz PID flight controller
├── drone_controller_cpp/    # Standalone C++20 (rclcpp) real-time 50 Hz PID controller
└── drone_controller_rust/   # Standalone Rust (rclrs 0.8 + ament_cargo) 50 Hz PID controller
```

### Decoupled ROS 2 Topic Interface
`gcs_dashboard.py` never computes PID math or publishes `/cmd_vel` directly:

| Direction | Topic | Type | Description |
| :--- | :--- | :--- | :--- |
| GCS → Controller | `/drone/arm` | `std_msgs/Bool` | Arm / Disarm motors |
| GCS → Controller | `/drone/hover_hold` | `std_msgs/Bool` | Wind hover position-hold toggle |
| GCS → Controller | `/drone/setpoint` | `geometry_msgs/Twist` | Pilot velocities (`linear.x/y/z`), direct roll (`angular.x`), yaw rate (`angular.z`) |
| GCS → Controller | `/drone/pid_gains` | `std_msgs/Float64MultiArray` | Live `[alt_kp, alt_ki, alt_kd, level_kp, level_ki, level_kd]` |
| Sim → Controller & GCS | `/imu/data` | `sensor_msgs/Imu` | 200 Hz IMU orientation & rates |
| Sim → Controller & GCS | `/altimeter/range` | `sensor_msgs/LaserScan` | 50 Hz downward lidar altimeter |
| Sim → Controller & GCS | `/odom` | `nav_msgs/Odometry` | 100 Hz odometry |
| Sim → GCS | `/baro/pressure`, `/mag/data` | `FluidPressure`, `MagneticField` | Barometer & magnetometer telemetry |
| Controller → Sim | `/cmd_vel` | `geometry_msgs/Twist` | Body velocity & attitude rate commands |
| Controller → Sim | `/prop/*/cmd_vel` | `std_msgs/Float64` | Differential rotor speeds (`front_left`, `front_right`, `Back_left`, `Back_right`) |

---

## 4 Rigid Gazebo Worlds (`drone_description/worlds/`)

Every terrain heightmap, ground plane, launch pad, building, wall, rubble mound, pillar, and tree trunk uses matching `<collision>` and `<visual>` geometries with rigid DART `<surface>` parameters (`kp=100000`, `kd=100`, `max_vel=0.01`, `min_depth=0.001`), paired with a primitive `<box>` collision on `base_link` (replacing the 62k-triangle STL mesh collision):

| CLI Argument | World File | Description |
| :--- | :--- | :--- |
| `world:=mountain` | `mountain_world.sdf` | Procedural alpine valley with rigid heightmap, launch pad, and tree trunk collisions |
| `world:=city` | `city_world.sdf` | Multi-story urban blocks, streets, rooftop helipads, bollards, and wind channels |
| `world:=forest` | `forest_world.sdf` | Dense tall pine & canopy forest with undulating rigid terrain and narrow flight corridors |
| `world:=disaster` | `disaster_world.sdf` | Post-earthquake zone with collapsed/tilted buildings, slabs, girders, broken pillars, and rubble mounds |

---

## Build Each Package Independently

> **Note for Rust (`ament_cargo`):** Ensure `colcon-cargo`, `colcon-ros-cargo`, and `cargo-ament-build` are installed and `~/.local/bin` + `~/.cargo/bin` are on your `PATH`.

```bash
source /opt/ros/lyrical/setup.bash
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
cd ~/ros2_ws

colcon build --packages-select drone_description
colcon build --packages-select drone_controller_py
colcon build --packages-select drone_controller_cpp
colcon build --packages-select drone_controller_rust
```

---

## 2-Command Execution Workflow

Always source your workspace first in both terminals:
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash
```

### Command 1 — Base Simulation + Bridge + PyQt5 GCS
Choose `mountain` (default), `city`, `forest`, or `disaster`:
```bash
ros2 launch drone_description sim_base.launch.py world:=mountain
```
*(You can also switch worlds live anytime using the **Terrain / Rigid World Selector** dropdown + **Load World** button inside the PyQt5 GCS window without crashing `parameter_bridge` or the active controller node.)*

### Command 2 — Launch ONE Swappable Flight Controller Backend

- **Python (`rclpy`):**
  ```bash
  ros2 run drone_controller_py pid_controller_py
  ```
- **C++20 (`rclcpp`, `MultiThreadedExecutor`, lock-free `std::atomic`, `mlockall`, `SCHED_FIFO`, CPU affinity):**
  ```bash
  ros2 run drone_controller_cpp pid_controller_cpp
  ```
- **Rust (`rclrs 0.8`, `ament_cargo`, dedicated 50 Hz `std::thread`, zero GC):**
  ```bash
  ros2 run drone_controller_rust pid_controller_rust
  ```

---

## Keyboard Controls (Focus GCS Window)

- `SPACE`: Arm / Disarm Drone
- `H`: Toggle Wind Hover Hold
- `W` / `S`: Forward / Back (`0.35 m/s`)
- `A` / `D`: Strafe Left / Right (`0.35 m/s`)
- `I` / `K`: Rise / Descend (`0.30 m/s`)
- `J` / `L`: Yaw Left / Right (`0.45 rad/s`)
- `Q` / `E`: Direct Roll Left (`-15°`) / Roll Right (`+15°`)

---

## Verification Summary

- **Individual builds:** All 4 packages (`drone_description`, `drone_controller_py`, `drone_controller_cpp`, `drone_controller_rust`) build independently with zero errors under ROS 2 Lyrical Luth.
- **Controller parity test:** Identical `/cmd_vel` and rotor outputs (`vx=+0.350 vy=-0.208 vz=+0.305 wx=+0.441 wy=+0.389 wz=+0.450 fl_rpm=49.7`) across Python, C++, and Rust for the same IMU/lidar/odom/setpoint/gain inputs.
- **Headless Gazebo rigid-collision tests (`gz sim -s -r`):**
  - `mountain`: stopped solidly on launch pad (`z = +0.34 → +0.03 m`) under `-1.5 m/s` downward command
  - `city`: stopped cleanly against `wall_east` (`x = +6.20 → +8.04 m`, wall face at `8.20 m`)
  - `forest`: stopped cleanly against tree trunk (`x = +2.60 → +3.74 m`, trunk face at `3.90 m`)
  - `disaster`: stopped cleanly against `pillar_1` (`x = +2.80 → +3.74 m`)
