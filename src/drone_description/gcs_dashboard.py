#!/usr/bin/env python3
"""
Decoupled PyQt5 Ground Control Station (GCS) for ROS 2 Lyrical Quadcopter.

Publishes operator commands & live PID gains on /drone/* topics only.
Does NOT run PID math or publish /cmd_vel directly.
"""

import argparse
import math
import os
import signal
import subprocess
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from PyQt5.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QApplication,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QVBoxLayout,
    QWidget,
)
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure, Imu, LaserScan, MagneticField
from std_msgs.msg import Bool, Float64MultiArray

WORLD_NAMES = {
    "mountain": "mountain_world",
    "city": "city_world",
    "forest": "forest_world",
    "disaster": "disaster_world",
}


class GcsRosNode(Node):
    """Lightweight ROS 2 bridge node for telemetry display & command publishing."""

    def __init__(self, on_telemetry):
        super().__init__("gcs_dashboard_node")
        self._on_telemetry = on_telemetry

        self.pub_arm = self.create_publisher(Bool, "/drone/arm", 10)
        self.pub_hover = self.create_publisher(Bool, "/drone/hover_hold", 10)
        self.pub_setpoint = self.create_publisher(Twist, "/drone/setpoint", 10)
        self.pub_gains = self.create_publisher(Float64MultiArray, "/drone/pid_gains", 10)

        self.create_subscription(Imu, "/imu/data", self.imu_cb, 10)
        self.create_subscription(LaserScan, "/altimeter/range", self.alt_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(FluidPressure, "/baro/pressure", self.baro_cb, 10)
        self.create_subscription(MagneticField, "/mag/data", self.mag_cb, 10)

        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.altitude = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pressure = 101325.0
        self.mag_heading = 0.0

        # Emit telemetry snapshot to Qt thread at 20 Hz
        self.create_timer(0.05, self._emit_snapshot)

    def imu_cb(self, msg: Imu):
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w
        self.roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        sinp = 2.0 * (qw * qy - qz * qx)
        self.pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
        self.yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

    def alt_cb(self, msg: LaserScan):
        if msg.ranges and not math.isinf(msg.ranges[0]) and not math.isnan(msg.ranges[0]):
            self.altitude = msg.ranges[0]

    def odom_cb(self, msg: Odometry):
        self.pos_x = msg.pose.pose.position.x
        self.pos_y = msg.pose.pose.position.y

    def baro_cb(self, msg: FluidPressure):
        self.pressure = msg.fluid_pressure

    def mag_cb(self, msg: MagneticField):
        self.mag_heading = math.degrees(math.atan2(msg.magnetic_field.y, msg.magnetic_field.x))

    def _emit_snapshot(self):
        self._on_telemetry({
            "roll": self.roll,
            "pitch": self.pitch,
            "yaw": self.yaw,
            "alt": self.altitude,
            "x": self.pos_x,
            "y": self.pos_y,
            "pressure": self.pressure,
            "heading": self.mag_heading,
        })

    def publish_arm(self, armed: bool):
        msg = Bool()
        msg.data = armed
        self.pub_arm.publish(msg)

    def publish_hover(self, hover: bool):
        msg = Bool()
        msg.data = hover
        self.pub_hover.publish(msg)

    def publish_setpoint(self, vx: float, vy: float, vz: float, roll_rad: float, yaw_rate: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.linear.z = float(vz)
        msg.angular.x = float(roll_rad)
        msg.angular.z = float(yaw_rate)
        self.pub_setpoint.publish(msg)

    def publish_gains(self, alt_kp, alt_ki, alt_kd, lvl_kp, lvl_ki, lvl_kd):
        msg = Float64MultiArray()
        msg.data = [float(alt_kp), float(alt_ki), float(alt_kd), float(lvl_kp), float(lvl_ki), float(lvl_kd)]
        self.pub_gains.publish(msg)


class RosWorker(QThread):
    telemetry_updated = pyqtSignal(dict)

    def __init__(self):
        super().__init__()
        self.node = GcsRosNode(self.telemetry_updated.emit)
        self._running = True

    def run(self):
        while self._running and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def stop(self):
        self._running = False
        self.wait(2000)


class SimManager:
    """Manages the Gazebo Sim process and drone spawning for live world switching."""

    def __init__(self, pkg_share: str, headless: bool = False):
        self.pkg_share = pkg_share
        self.headless = headless
        self.urdf_path = os.path.join(pkg_share, "urdf", "Final assembly 2.urdf")
        self.gz_proc = None
        self.spawn_proc = None

        src_dir = os.path.expanduser("~/ros2_ws/src")
        share_parent = os.path.dirname(pkg_share)
        extra_paths = [share_parent, src_dir, os.path.expanduser("~/gz/models")]
        existing = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
        if existing:
            extra_paths.append(existing)
        self.env = os.environ.copy()
        self.env["GZ_SIM_RESOURCE_PATH"] = ":".join(extra_paths)

    def world_path(self, world_key: str) -> str:
        sdf_name = f"{WORLD_NAMES[world_key]}.sdf"
        return os.path.join(self.pkg_share, "worlds", sdf_name)

    def start_world(self, world_key: str):
        self.stop()
        sdf_path = self.world_path(world_key)
        args = ["gz", "sim", "-r"]
        if self.headless:
            args.append("-s")
        args.append(sdf_path)
        self.gz_proc = subprocess.Popen(
            args,
            env=self.env,
            start_new_session=True,
        )

    def spawn_drone(self):
        if self.gz_proc is None or self.gz_proc.poll() is not None:
            return
        self.spawn_proc = subprocess.Popen(
            [
                "ros2", "run", "ros_gz_sim", "create",
                "-name", "drone",
                "-file", self.urdf_path,
                "-x", "0.0", "-y", "0.0", "-z", "0.25",
            ],
            env=self.env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    def stop(self):
        if self.spawn_proc is not None and self.spawn_proc.poll() is None:
            try:
                self.spawn_proc.terminate()
                self.spawn_proc.wait(timeout=2)
            except Exception:
                self.spawn_proc.kill()
        self.spawn_proc = None

        if self.gz_proc is not None and self.gz_proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.gz_proc.pid), signal.SIGTERM)
                self.gz_proc.wait(timeout=4)
            except Exception:
                try:
                    os.killpg(os.getpgid(self.gz_proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        self.gz_proc = None


class GcsDashboard(QMainWindow):
    def __init__(self, worker: RosWorker, active_world: str, sim_manager=None):
        super().__init__()
        self.worker = worker
        self.node = worker.node
        self.sim_manager = sim_manager
        self.active_world = active_world if active_world in WORLD_NAMES else "mountain"

        self.armed = False
        self.hover_hold = False
        self.pilot_vx = 0.0
        self.pilot_vy = 0.0
        self.pilot_vz = 0.0
        self.pilot_yaw = 0.0
        self.pilot_roll_cmd = 0.0

        self.setWindowTitle("ROS 2 Modular Drone GCS (Controller-Agnostic)")
        self.setMinimumWidth(540)
        self.setFocusPolicy(Qt.StrongFocus)

        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)

        # World Selector
        world_box = QGroupBox("Terrain / Rigid World Selector")
        world_row = QHBoxLayout(world_box)
        self.cmb_world = QComboBox()
        self.cmb_world.addItems(["mountain", "city", "forest", "disaster"])
        self.cmb_world.setCurrentText(self.active_world)
        self.cmb_world.setFocusPolicy(Qt.ClickFocus)
        self.btn_load_world = QPushButton("Load World")
        self.btn_load_world.setStyleSheet("background-color: #00695c; color: white; font-weight: bold; padding: 6px;")
        self.btn_load_world.clicked.connect(self.load_selected_world)
        self.lbl_world_status = QLabel(f"Active: {WORLD_NAMES[self.active_world]}")
        world_row.addWidget(QLabel("World:"))
        world_row.addWidget(self.cmb_world)
        world_row.addWidget(self.btn_load_world)
        world_row.addWidget(self.lbl_world_status)
        layout.addWidget(world_box)

        # Arm & Hover Hold Buttons
        btn_row = QHBoxLayout()
        self.btn_arm = QPushButton("ARM DRONE (Space)")
        self.btn_arm.setStyleSheet("background-color: #2e7d32; color: white; font-weight: bold; padding: 8px;")
        self.btn_arm.clicked.connect(self.toggle_arm)

        self.btn_hover = QPushButton("WIND HOVER HOLD: OFF (H)")
        self.btn_hover.setStyleSheet("background-color: #455a64; color: white; font-weight: bold; padding: 8px;")
        self.btn_hover.clicked.connect(self.toggle_hover)

        btn_row.addWidget(self.btn_arm)
        btn_row.addWidget(self.btn_hover)
        layout.addLayout(btn_row)

        # Live Telemetry
        telem_box = QGroupBox("Simulated Sensor Telemetry (QThread + pyqtSignal)")
        t_grid = QGridLayout(telem_box)
        self.lbl_alt = QLabel("Altitude (Lidar): 0.00 m")
        self.lbl_att = QLabel("Roll: 0.0° (Tgt: 0.0°) | Pitch: 0.0° | Yaw: 0.0°")
        self.lbl_pos = QLabel("Position X: 0.00 m | Y: 0.00 m | Baro: 101325.0 Pa | Mag: 0.0°")
        t_grid.addWidget(self.lbl_alt, 0, 0)
        t_grid.addWidget(self.lbl_att, 1, 0)
        t_grid.addWidget(self.lbl_pos, 2, 0)
        layout.addWidget(telem_box)

        # Live PID Gain Publisher (/drone/pid_gains)
        pid_box = QGroupBox("Live PID Gains → /drone/pid_gains")
        p_grid = QGridLayout(pid_box)
        self.spin_kp = self._make_spin(1.4, self.publish_pid)
        self.spin_ki = self._make_spin(0.25, self.publish_pid)
        self.spin_kd = self._make_spin(0.45, self.publish_pid)
        p_grid.addWidget(QLabel("Alt Kp:"), 0, 0); p_grid.addWidget(self.spin_kp, 0, 1)
        p_grid.addWidget(QLabel("Alt Ki:"), 0, 2); p_grid.addWidget(self.spin_ki, 0, 3)
        p_grid.addWidget(QLabel("Alt Kd:"), 0, 4); p_grid.addWidget(self.spin_kd, 0, 5)

        self.spin_r_kp = self._make_spin(4.5, self.publish_pid)
        self.spin_r_ki = self._make_spin(0.4, self.publish_pid)
        self.spin_r_kd = self._make_spin(0.35, self.publish_pid)
        p_grid.addWidget(QLabel("Level Kp:"), 1, 0); p_grid.addWidget(self.spin_r_kp, 1, 1)
        p_grid.addWidget(QLabel("Level Ki:"), 1, 2); p_grid.addWidget(self.spin_r_ki, 1, 3)
        p_grid.addWidget(QLabel("Level Kd:"), 1, 4); p_grid.addWidget(self.spin_r_kd, 1, 5)
        layout.addWidget(pid_box)

        # Live Wind Disturbance Controller
        wind_box = QGroupBox("Live Wind Disturbance Injector")
        w_grid = QGridLayout(wind_box)
        self.spin_wind_spd = QDoubleSpinBox()
        self.spin_wind_spd.setRange(0.0, 20.0)
        self.spin_wind_spd.setSingleStep(0.5)
        self.spin_wind_spd.setValue(2.8)
        self.spin_wind_spd.setSuffix(" m/s")
        self.spin_wind_spd.setFocusPolicy(Qt.ClickFocus)

        self.spin_wind_dir = QDoubleSpinBox()
        self.spin_wind_dir.setRange(0.0, 360.0)
        self.spin_wind_dir.setSingleStep(15.0)
        self.spin_wind_dir.setValue(25.0)
        self.spin_wind_dir.setSuffix("°")
        self.spin_wind_dir.setFocusPolicy(Qt.ClickFocus)

        self.btn_apply_wind = QPushButton("Apply Wind")
        self.btn_apply_wind.setStyleSheet("background-color: #1565c0; color: white; font-weight: bold; padding: 5px;")
        self.btn_apply_wind.clicked.connect(self.apply_wind)

        w_grid.addWidget(QLabel("Speed:"), 0, 0); w_grid.addWidget(self.spin_wind_spd, 0, 1)
        w_grid.addWidget(QLabel("Direction:"), 0, 2); w_grid.addWidget(self.spin_wind_dir, 0, 3)
        w_grid.addWidget(self.btn_apply_wind, 0, 4)
        layout.addWidget(wind_box)

        # Controls Legend
        help_lbl = QLabel(
            "Flight Controls → /drone/setpoint (run ONE controller node separately):\n"
            "  SPACE : Arm / Disarm Drone (/drone/arm)\n"
            "  H     : Toggle Wind Hover Hold (/drone/hover_hold)\n"
            "  I / K : Rise / Descend (0.30 m/s)\n"
            "  J / L : Yaw Left / Right (0.45 rad/s)\n"
            "  Q / E : Direct Roll Left (-15°) / Roll Right (+15°)\n"
            "  W / S : Forward / Back (0.35 m/s)  |  A / D : Strafe Left / Right"
        )
        layout.addWidget(help_lbl)

        self.worker.telemetry_updated.connect(self.on_telemetry)

        # Periodically republish setpoint & arm/gains at 20 Hz so swapped controllers sync instantly
        self.cmd_timer = QTimer(self)
        self.cmd_timer.timeout.connect(self._broadcast_state)
        self.cmd_timer.start(50)
        self._gain_tick = 0

        if self.sim_manager is not None:
            self.lbl_world_status.setText(f"Starting {WORLD_NAMES[self.active_world]}...")
            QTimer.singleShot(100, self._boot_initial_world)

    def _boot_initial_world(self):
        if self.sim_manager is None:
            return
        self.sim_manager.start_world(self.active_world)
        QTimer.singleShot(3500, self._finish_spawn)

    def _finish_spawn(self):
        if self.sim_manager is not None:
            self.sim_manager.spawn_drone()
        self.lbl_world_status.setText(f"Active: {WORLD_NAMES[self.active_world]}")
        self.btn_load_world.setEnabled(True)

    def load_selected_world(self):
        target = self.cmb_world.currentText()
        if target not in WORLD_NAMES:
            return
        # Safe disarm before switching world
        if self.armed:
            self.toggle_arm()
        self.active_world = target
        if self.sim_manager is None:
            self.lbl_world_status.setText(f"Wind target: {WORLD_NAMES[target]} (external sim)")
            self.setFocus()
            return

        self.btn_load_world.setEnabled(False)
        self.lbl_world_status.setText(f"Switching to {WORLD_NAMES[target]}...")
        self.sim_manager.start_world(target)
        QTimer.singleShot(3500, self._finish_spawn)
        self.setFocus()

    def _make_spin(self, val, cb):
        s = QDoubleSpinBox()
        s.setRange(0.0, 25.0)
        s.setSingleStep(0.1)
        s.setValue(val)
        s.setFocusPolicy(Qt.ClickFocus)
        s.valueChanged.connect(cb)
        return s

    def publish_pid(self):
        self.node.publish_gains(
            self.spin_kp.value(),
            self.spin_ki.value(),
            self.spin_kd.value(),
            self.spin_r_kp.value(),
            self.spin_r_ki.value(),
            self.spin_r_kd.value(),
        )

    def _broadcast_state(self):
        self.node.publish_setpoint(
            self.pilot_vx, self.pilot_vy, self.pilot_vz, self.pilot_roll_cmd, self.pilot_yaw
        )
        self._gain_tick += 1
        if self._gain_tick >= 20:  # Sync gains/arm/hover every 1s for hot-swapped controllers
            self._gain_tick = 0
            self.publish_pid()
            self.node.publish_arm(self.armed)
            self.node.publish_hover(self.hover_hold)

    def apply_wind(self):
        spd = self.spin_wind_spd.value()
        rad = math.radians(self.spin_wind_dir.value())
        wx = spd * math.cos(rad)
        wy = spd * math.sin(rad)
        world_name = WORLD_NAMES[self.active_world]
        payload = f"linear_velocity: {{x: {wx:.3f}, y: {wy:.3f}, z: 0.0}}, enable_wind: true"
        subprocess.Popen(
            ["gz", "topic", "-t", f"/world/{world_name}/wind", "-m", "gz.msgs.Wind", "-p", payload],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        self.setFocus()

    def toggle_arm(self):
        self.armed = not self.armed
        self.node.publish_arm(self.armed)
        if self.armed:
            self.btn_arm.setText("DISARM DRONE (Space)")
            self.btn_arm.setStyleSheet("background-color: #c62828; color: white; font-weight: bold; padding: 8px;")
        else:
            self.hover_hold = False
            self.node.publish_hover(False)
            self.btn_hover.setText("WIND HOVER HOLD: OFF (H)")
            self.btn_hover.setStyleSheet("background-color: #455a64; color: white; font-weight: bold; padding: 8px;")
            self.btn_arm.setText("ARM DRONE (Space)")
            self.btn_arm.setStyleSheet("background-color: #2e7d32; color: white; font-weight: bold; padding: 8px;")

    def toggle_hover(self):
        if not self.armed:
            return
        self.hover_hold = not self.hover_hold
        self.node.publish_hover(self.hover_hold)
        if self.hover_hold:
            self.btn_hover.setText("WIND HOVER HOLD: ON (H)")
            self.btn_hover.setStyleSheet("background-color: #ef6c00; color: white; font-weight: bold; padding: 8px;")
        else:
            self.btn_hover.setText("WIND HOVER HOLD: OFF (H)")
            self.btn_hover.setStyleSheet("background-color: #455a64; color: white; font-weight: bold; padding: 8px;")

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        k = event.key()
        v_xy = 0.35
        v_z = 0.30
        w_yaw = 0.45
        roll_angle = math.radians(15.0)

        if k == Qt.Key_Space:
            self.toggle_arm()
        elif k == Qt.Key_H:
            self.toggle_hover()
        elif k == Qt.Key_W:
            self.pilot_vx = v_xy
        elif k == Qt.Key_S:
            self.pilot_vx = -v_xy
        elif k == Qt.Key_A:
            self.pilot_vy = v_xy
        elif k == Qt.Key_D:
            self.pilot_vy = -v_xy
        elif k == Qt.Key_I:
            self.pilot_vz = v_z
        elif k == Qt.Key_K:
            self.pilot_vz = -v_z
        elif k == Qt.Key_J:
            self.pilot_yaw = w_yaw
        elif k == Qt.Key_L:
            self.pilot_yaw = -w_yaw
        elif k == Qt.Key_Q:
            self.pilot_roll_cmd = -roll_angle
        elif k == Qt.Key_E:
            self.pilot_roll_cmd = roll_angle
        self.node.publish_setpoint(
            self.pilot_vx, self.pilot_vy, self.pilot_vz, self.pilot_roll_cmd, self.pilot_yaw
        )

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        k = event.key()
        if k in (Qt.Key_W, Qt.Key_S):
            self.pilot_vx = 0.0
        elif k in (Qt.Key_A, Qt.Key_D):
            self.pilot_vy = 0.0
        elif k in (Qt.Key_I, Qt.Key_K):
            self.pilot_vz = 0.0
        elif k in (Qt.Key_J, Qt.Key_L):
            self.pilot_yaw = 0.0
        elif k in (Qt.Key_Q, Qt.Key_E):
            self.pilot_roll_cmd = 0.0
        self.node.publish_setpoint(
            self.pilot_vx, self.pilot_vy, self.pilot_vz, self.pilot_roll_cmd, self.pilot_yaw
        )

    def on_telemetry(self, d: dict):
        self.lbl_alt.setText(f"Altitude (Lidar): {d['alt']:.2f} m")
        self.lbl_att.setText(
            f"Roll: {math.degrees(d['roll']):.1f}° (Tgt: {math.degrees(self.pilot_roll_cmd):.1f}°) | "
            f"Pitch: {math.degrees(d['pitch']):.1f}° | Yaw: {math.degrees(d['yaw']):.1f}°"
        )
        self.lbl_pos.setText(
            f"Position X: {d['x']:.2f} m | Y: {d['y']:.2f} m | "
            f"Baro: {d['pressure']:.1f} Pa | Mag: {d['heading']:.1f}°"
        )

    def closeEvent(self, event):
        self.cmd_timer.stop()
        if self.sim_manager is not None:
            self.sim_manager.stop()
        super().closeEvent(event)


def parse_args():
    parser = argparse.ArgumentParser(description="ROS 2 Modular Drone GCS Dashboard")
    parser.add_argument("--world", default="mountain", choices=list(WORLD_NAMES.keys()))
    parser.add_argument("--manage-sim", action="store_true", help="Launch and switch gz sim worlds from GUI")
    parser.add_argument("--headless", action="store_true", help="Run gz sim in headless server mode")
    args, _ = parser.parse_known_args()
    return args


def main():
    args = parse_args()
    rclpy.init()
    worker = RosWorker()
    worker.start()

    sim_manager = None
    if args.manage_sim:
        pkg_share = get_package_share_directory("drone_description")
        sim_manager = SimManager(pkg_share, headless=args.headless)

    app = QApplication(sys.argv)
    win = GcsDashboard(worker, active_world=args.world, sim_manager=sim_manager)

    def _sig_handler(*_):
        if sim_manager is not None:
            sim_manager.stop()
        app.quit()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    win.show()
    exit_code = app.exec_()

    if sim_manager is not None:
        sim_manager.stop()
    worker.stop()
    worker.node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
