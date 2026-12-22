<div align="center">

# Quadcopter Simulation — ROS 2 Lyrical Modular

**A modular ROS 2 Lyrical Luth + Gazebo Sim 10 quadcopter platform with 4 rigid environments, a decoupled PyQt5 Ground Control Station, and 3 drop-in interchangeable flight controllers in Python, C++20, and Rust.**

[![Release](https://img.shields.io/github/v/release/Krishsolders/quadcopter-ros2-lyrical-modular?color=2e7d32&label=stable)](https://github.com/Krishsolders/quadcopter-ros2-lyrical-modular/releases/latest)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 2](https://img.shields.io/badge/ROS%202-Lyrical%20Luth-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Gazebo](https://img.shields.io/badge/Gazebo%20Sim-10-F58113)](https://gazebosim.org/)
[![Python](https://img.shields.io/badge/Python-rclpy-3776AB?logo=python&logoColor=white)](src/drone_controller_py)
[![C++20](https://img.shields.io/badge/C%2B%2B-20%20rclcpp-00599C?logo=cplusplus&logoColor=white)](src/drone_controller_cpp)
[![Rust](https://img.shields.io/badge/Rust-rclrs%200.8-000000?logo=rust&logoColor=white)](src/drone_controller_rust)

</div>

---

## Architecture

The simulation, bridge, sensors, and PyQt5 GCS UI stay running while **only the 50 Hz flight controller backend swaps** between Python, C++20, and Rust:

```mermaid
flowchart LR
    subgraph GCS["PyQt5 GCS (gcs_dashboard.py)"]
        UI["World Switcher · Wind Injector\nPID Tuner · Keyboard Controls"]
    end

    subgraph CTRL["Swap ONE Controller Backend (50 Hz)"]
        PY["drone_controller_py\n(rclpy)"]
        CPP["drone_controller_cpp\n(C++20 · rclcpp · RT)"]
        RS["drone_controller_rust\n(Rust · rclrs 0.8)"]
    end

    subgraph SIM["Gazebo Sim 10 + ros_gz_bridge"]
        GZ["4 Rigid Worlds\n(mountain · city · forest · disaster)"]
    end

    UI -- "/drone/arm, /drone/hover_hold\n/drone/setpoint, /drone/pid_gains" --> CTRL
    CTRL -- "/cmd_vel\n/prop/*/cmd_vel" --> GZ
    GZ -- "/imu/data (200 Hz)\n/altimeter/range (50 Hz)\n/odom (100 Hz)" --> CTRL
    GZ -- "telemetry" --> UI
```

---

## Repository Structure

```text
.
├── src/
│   ├── drone_description/       # URDF, STL meshes, 4 rigid SDF worlds, ros_gz_bridge, decoupled PyQt5 GCS
│   ├── drone_controller_py/     # Standalone ament_python (rclpy) 50 Hz PID controller
│   ├── drone_controller_cpp/    # Standalone ament_cmake C++20 (rclcpp) real-time 50 Hz PID controller
│   └── drone_controller_rust/   # Standalone ament_cargo Rust (rclrs 0.8) 50 Hz PID controller
├── CHANGELOG.md
├── LICENSE                      # Apache-2.0
└── README.md
```

### Branches & Releases

| Branch / Tag | Purpose |
| :--- | :--- |
| `main` *(default)* · [`v1.0.0`](https://github.com/Krishsolders/quadcopter-ros2-lyrical-modular/releases/tag/v1.0.0) | **Stable modular architecture** — 4 packages, 4 rigid worlds, Py/C++20/Rust controllers, GUI/EGL fixes |
| `backup/working-monolith-v1` · [`v0.1.0`](https://github.com/Krishsolders/quadcopter-ros2-lyrical-modular/releases/tag/v0.1.0) | Untouched original monolithic baseline (`flight_dashboard.py`) preserved for reference |

---

## 4 Rigid Gazebo Worlds

Every heightmap, ground plane, launch pad, building, wall, rubble mound, pillar, and tree trunk has matching `<collision>` and `<visual>` geometries with rigid DART `<surface>` properties (`kp=100000`, `kd=100`, `max_vel=0.01`, `min_depth=0.001`), paired with a watertight primitive `<box>` collision on `base_link` (`0.30 × 0.30 × 0.056 m`):

| CLI Argument | World File | Environment |
| :--- | :--- | :--- |
| `world:=mountain` | `mountain_world.sdf` | Alpine valley heightmap, launch pad, and rigid pine/eucalyptus trunks |
| `world:=city` | `city_world.sdf` | Multi-story buildings, streets, rooftop helipads, bollards, and wind channels |
| `world:=forest` | `forest_world.sdf` | Undulating forest terrain with dense rigid tree trunks and narrow flight corridors |
| `world:=disaster` | `disaster_world.sdf` | Collapsed/tilted buildings, leaning slabs, girders, broken pillars, and rubble mounds |

---

## Performance Comparison (Python vs C++20 vs Rust)

Measured on Ubuntu 26.04 LTS / ROS 2 Lyrical Luth over 3 s at 50 Hz under 200 Hz IMU load:

| Metric | Python (`rclpy`) | C++20 (`rclcpp`) | Rust (`rclrs 0.8`) |
| :--- | :---: | :---: | :---: |
| **Startup Latency** | `630.4 ms` | **`339.8 ms`** | `340.5 ms` |
| **Control Loop Rate** | `50.00 Hz` | `50.00 Hz` | `50.00 Hz` |
| **Loop Period (`dt ± σ`)** | `20.00 ± 0.11 ms` | `20.00 ± 0.11 ms` | **`20.00 ± 0.08 ms`** |
| **Worst-case `dt`** | `20.31 ms` | `20.25 ms` | **`20.21 ms`** |
| **Peak RSS Memory** | `82.1 MB` | `34.2 MB` | **`31.2 MB`** |
| **Output Parity** | Exact match | Exact match | Exact match |
| **Concurrency** | Single-threaded `rclpy.spin()` | `MultiThreadedExecutor` (3 threads) + `CallbackGroup`s + `mlockall` + `SCHED_FIFO` + CPU affinity | `BasicExecutor` + dedicated `std::thread` + lock-free `AtomicU64` |

*(Build Rust with `--cargo-args --release` for a compact optimized binary.)*

---

## Build Each Package Independently

> For `drone_controller_rust`, ensure `colcon-cargo`, `colcon-ros-cargo`, and `cargo-ament-build` are installed and `~/.local/bin` + `~/.cargo/bin` are on `PATH`.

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

## Quick Start (2-Command Workflow)

Source your workspace once per terminal:
```bash
source ~/ros2_ws/install/setup.bash
```

### Terminal 1 — Base Simulation + Bridge + PyQt5 GCS
```bash
ros2 launch drone_description sim_base.launch.py world:=mountain
```
*(Swap `mountain` for `city`, `forest`, or `disaster` — or switch live from the GUI **World Selector** dropdown.)*

### Terminal 2 — Run ONE Controller Backend
```bash
ros2 run drone_controller_py pid_controller_py      # Python (rclpy)
ros2 run drone_controller_cpp pid_controller_cpp    # C++20 (rclcpp)
ros2 run drone_controller_rust pid_controller_rust  # Rust (rclrs 0.8)
```

### Keyboard Controls *(keep the PyQt5 GCS window focused)*

| Key | Action |
| :--- | :--- |
| `SPACE` | Arm / Disarm drone |
| `H` | Toggle Wind Hover Hold |
| `W` / `S` | Forward / Back (`0.35 m/s`) |
| `A` / `D` | Strafe Left / Right (`0.35 m/s`) |
| `I` / `K` | Rise / Descend (`0.30 m/s`) |
| `J` / `L` | Yaw Left / Right (`0.45 rad/s`) |
| `Q` / `E` | Direct Roll Left (`-15°`) / Roll Right (`+15°`) |

---

## ROS 2 Topic Interface

| Direction | Topic | Type | Description |
| :--- | :--- | :--- | :--- |
| GCS → Controller | `/drone/arm` | `std_msgs/Bool` | Arm / disarm motors |
| GCS → Controller | `/drone/hover_hold` | `std_msgs/Bool` | Wind hover position hold |
| GCS → Controller | `/drone/setpoint` | `geometry_msgs/Twist` | Pilot velocities, direct roll (`angular.x`), yaw rate (`angular.z`) |
| GCS → Controller | `/drone/pid_gains` | `std_msgs/Float64MultiArray` | Live `[alt_kp, alt_ki, alt_kd, level_kp, level_ki, level_kd]` |
| Sim → All | `/imu/data` | `sensor_msgs/Imu` | 200 Hz IMU |
| Sim → All | `/altimeter/range` | `sensor_msgs/LaserScan` | 50 Hz downward lidar altimeter |
| Sim → All | `/odom` | `nav_msgs/Odometry` | 100 Hz odometry |
| Controller → Sim | `/cmd_vel` | `geometry_msgs/Twist` | Body velocity & attitude rate commands |
| Controller → Sim | `/prop/*/cmd_vel` | `std_msgs/Float64` | Differential rotor speeds |

---

## Verification

- **Controller parity test:** Identical `/cmd_vel` and rotor commands across Python, C++20, and Rust (`vx=+0.350 vy=-0.208 vz=+0.305 wx=+0.441 wy=+0.389 wz=+0.450 fl_rpm=49.7`).
- **Rigid collision tests (`gz sim -s -r`):**
  - `mountain`: held solidly on launch pad (`z = +0.34 → +0.03 m`) under `-1.5 m/s` downward thrust
  - `city`: stopped at `wall_east` (`x = +6.20 → +8.04 m`, wall face at `8.20 m`)
  - `forest`: stopped at rigid tree trunk (`x = +2.60 → +3.74 m`, trunk face at `3.90 m`)
  - `disaster`: stopped at tilted `pillar_1` (`x = +2.80 → +3.74 m`)

---

## License

Licensed under the [Apache License 2.0](LICENSE).
