# Changelog

All notable changes to this project are documented in this file.

## [v1.0.0] — Stable Modular Release (`main`)

### Added
- **Modular 4-package ROS 2 architecture** so each package builds independently via `colcon build --packages-select <pkg>`:
  - `drone_description`: URDF, meshes, 4 rigid SDF worlds, `ros_gz_bridge`, and decoupled PyQt5 GCS dashboard (`gcs_dashboard.py`).
  - `drone_controller_py`: standalone `ament_python` (`rclpy`) 50 Hz PID flight controller.
  - `drone_controller_cpp`: standalone `ament_cmake` C++20 (`rclcpp`) real-time 50 Hz PID controller with `MultiThreadedExecutor`, isolated `CallbackGroup`s, lock-free `std::atomic` state, `mlockall`, CPU core pinning, and optional `SCHED_FIFO` fallback.
  - `drone_controller_rust`: standalone `ament_cargo` Rust (`rclrs 0.8.0` + `rosidl_runtime_rs 0.7.0`) 50 Hz PID controller with Lyrical `BufferFlags` C ABI bindings, dedicated `std::thread`, and lock-free atomics.
- **4 GPU-optimized rigid Gazebo worlds** (`mountain`, `city`, `forest`, `disaster`) with matching `<collision>` and `<visual>` geometries and DART `<surface>` parameters (`kp=100000`, `kd=100`, `max_vel=0.01`, `min_depth=0.001`).
- **World selection via CLI (`world:=mountain|city|forest|disaster`) and live PyQt5 GCS dropdown** without crashing `parameter_bridge` or the active controller.
- **System Link Status indicators** inside the GCS UI (Gazebo `/odom` link, read-only Controller `/cmd_vel` link, active key display).
- **Apache-2.0 `LICENSE`**, architecture documentation, and verified Py / C++20 / Rust benchmarks.

### Fixed
- Replaced the 62,630-triangle raw `base_link.STL` mesh collision with a watertight primitive `<box>` (`0.30 × 0.30 × 0.056 m`) and cleared the downward lidar altimeter pose.
- Fixed black-screen / `libEGL` `dri2` errors on hybrid Intel + NVIDIA Wayland systems via `QT_QPA_PLATFORM=xcb` and NVIDIA PRIME EGL offload.
- Fixed button clicks stealing keyboard focus in the PyQt5 GCS (`Qt.NoFocus` + window-level `eventFilter` + automatic spawn retries).
- Caught `ExternalShutdownException` cleanly in `pid_controller_py`.

### Changed
- Cleaned redundant legacy artifacts (`backup/`, `export.log`, empty `drone_teleop.py`, and machine-specific `meshes/meshes` symlink) from `main`; the untouched original baseline remains preserved on branch `backup/working-monolith-v1` and tag `v0.1.0`.
- Updated `CMakeLists.txt` for ROS 2 Lyrical Luth (removed deprecated `ament_target_dependencies` in `drone_controller_cpp`).

---

## [v0.1.0] — Original Monolith Baseline (`backup/working-monolith-v1`)
- Single-package `drone_description` combining Gazebo launch, `ros_gz_bridge`, PyQt5 UI, and PID control inside `flight_dashboard.py`.
- Procedural `mountain_world.sdf` baseline preserved intact for reference.
