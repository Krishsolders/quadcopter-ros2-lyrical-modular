#!/usr/bin/env python3
import sys, math, subprocess
import rclpy
from rclpy.node import Node
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
                             QHBoxLayout, QLabel, QPushButton, QGroupBox,
                             QGridLayout, QDoubleSpinBox)
from PyQt5.QtCore import Qt, QTimer, QThread

from std_msgs.msg import Float64
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, LaserScan, FluidPressure, MagneticField
from nav_msgs.msg import Odometry


class RosWorker(QThread):
    def __init__(self, node):
        super().__init__()
        self.node = node

    def run(self):
        rclpy.spin(self.node)


class PID:
    def __init__(self, kp, ki, kd, limit=1.5):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit
        self.integral = 0.0
        self.prev_err = 0.0

    def reset(self):
        self.integral = 0.0
        self.prev_err = 0.0

    def compute(self, error, dt):
        self.integral = max(-self.limit, min(self.limit, self.integral + error * dt))
        derivative = (error - self.prev_err) / dt if dt > 0 else 0.0
        self.prev_err = error
        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(-self.limit, min(self.limit, out))


class DroneFlightNode(Node):
    def __init__(self):
        super().__init__('flight_dashboard_node')

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_fl = self.create_publisher(Float64, '/prop/front_left/cmd_vel', 10)
        self.pub_fr = self.create_publisher(Float64, '/prop/front_right/cmd_vel', 10)
        self.pub_bl = self.create_publisher(Float64, '/prop/Back_left/cmd_vel', 10)
        self.pub_br = self.create_publisher(Float64, '/prop/Back_right/cmd_vel', 10)

        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.create_subscription(LaserScan, '/altimeter/range', self.alt_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(FluidPressure, '/baro/pressure', self.baro_cb, 10)
        self.create_subscription(MagneticField, '/mag/data', self.mag_cb, 10)

        # Live Sensor States
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.altitude = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pressure = 101325.0
        self.mag_heading = 0.0

        # Flight & Low-Sensitivity Controls
        self.armed = False
        self.hover_hold = False
        self.target_alt = 0.0
        self.hold_x = 0.0
        self.hold_y = 0.0

        # Gentle pilot inputs
        self.pilot_vx = 0.0
        self.pilot_vy = 0.0
        self.pilot_vz = 0.0
        self.pilot_yaw = 0.0
        self.pilot_roll_cmd = 0.0   # Direct roll angle command (rad)

        # Closed-loop PIDs: Altitude (Z), Position (X/Y), and Roll/Pitch
        self.pid_z = PID(kp=1.4, ki=0.25, kd=0.45, limit=1.2)
        self.pid_xy = PID(kp=0.6, ki=0.05, kd=0.20, limit=0.8)
        self.pid_roll = PID(kp=4.5, ki=0.4, kd=0.35, limit=2.5)
        self.pid_pitch = PID(kp=4.5, ki=0.4, kd=0.35, limit=2.5)

        self.dt = 0.02  # 50 Hz control loop
        self.create_timer(self.dt, self.control_loop)

    def imu_cb(self, msg: Imu):
        qx, qy, qz, qw = msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w
        self.roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        sinp = 2.0 * (qw * qy - qz * qx)
        self.pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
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

    # =========================================================================
    # CLOSED-LOOP PID CONTROLLER (RISE/DESCEND, YAW, DIRECT ROLL & LEVELING)
    # =========================================================================
    def compute_pid_velocities(self):
        # 1. Rise / Descend (Altitude loop)
        if abs(self.pilot_vz) > 0.01:
            self.target_alt = max(0.0, min(40.0, self.target_alt + self.pilot_vz * self.dt))
            vz_cmd = self.pilot_vz
        else:
            vz_cmd = self.pid_z.compute(self.target_alt - self.altitude, self.dt)

        # 2. Horizontal movement + Roll-induced lateral drift vs. Wind Hold
        roll_lateral_vy = -math.sin(self.roll) * 1.2  # Rolling right/left naturally translates sideways
        if abs(self.pilot_vx) > 0.01 or abs(self.pilot_vy) > 0.01 or abs(self.pilot_roll_cmd) > 0.01:
            self.hold_x = self.pos_x
            self.hold_y = self.pos_y
            vx_cmd = self.pilot_vx
            vy_cmd = self.pilot_vy + roll_lateral_vy
        elif self.hover_hold:
            err_x = self.hold_x - self.pos_x
            err_y = self.hold_y - self.pos_y
            vx_cmd = self.pid_xy.compute(err_x * math.cos(self.yaw) + err_y * math.sin(self.yaw), self.dt)
            vy_cmd = self.pid_xy.compute(-err_x * math.sin(self.yaw) + err_y * math.cos(self.yaw), self.dt)
        else:
            vx_cmd = 0.0
            vy_cmd = 0.0

        # 3. Direct Roll & Pitch PID Tracking (Q/E commands direct roll angle)
        target_roll = self.pilot_roll_cmd if abs(self.pilot_roll_cmd) > 0.001 else (-self.pilot_vy * 0.22)
        target_pitch = vx_cmd * 0.22
        wx_cmd = self.pid_roll.compute(target_roll - self.roll, self.dt)
        wy_cmd = self.pid_pitch.compute(target_pitch - self.pitch, self.dt)

        return vx_cmd, vy_cmd, vz_cmd, wx_cmd, wy_cmd, self.pilot_yaw

    def control_loop(self):
        twist = Twist()
        if not self.armed:
            self.pub_cmd.publish(twist)
            for pub in (self.pub_fl, self.pub_fr, self.pub_bl, self.pub_br):
                m = Float64(); m.data = 0.0; pub.publish(m)
            return

        vx, vy, vz, wx, wy, wz = self.compute_pid_velocities()
        twist.linear.x = float(vx)
        twist.linear.y = float(vy)
        twist.linear.z = float(vz)
        twist.angular.x = float(wx)
        twist.angular.y = float(wy)
        twist.angular.z = float(wz)
        self.pub_cmd.publish(twist)

        # Spin all 4 propellers proportionally to thrust + roll/pitch corrections
        base_rpm = 45.0 + vz * 15.0
        for pub, diff in [
            (self.pub_fl, base_rpm - wy * 3.0 + wx * 3.0),
            (self.pub_fr, base_rpm - wy * 3.0 - wx * 3.0),
            (self.pub_bl, base_rpm + wy * 3.0 + wx * 3.0),
            (self.pub_br, base_rpm + wy * 3.0 - wx * 3.0),
        ]:
            m = Float64()
            m.data = float(max(15.0, diff))
            pub.publish(m)


class FlightDashboard(QMainWindow):
    def __init__(self, node: DroneFlightNode):
        super().__init__()
        self.node = node
        self.setWindowTitle("ROS 2 Drone Control, Roll/Alt PID & Wind Tuner")
        self.setMinimumWidth(510)
        self.setFocusPolicy(Qt.StrongFocus)

        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)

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
        telem_box = QGroupBox("Simulated Sensor Telemetry")
        t_grid = QGridLayout(telem_box)
        self.lbl_alt = QLabel("Altitude (Lidar): 0.00 m | Target Alt: 0.00 m")
        self.lbl_att = QLabel("Roll: 0.0° (Target: 0.0°) | Pitch: 0.0° | Yaw: 0.0°")
        self.lbl_pos = QLabel("Position X: 0.00 m | Y: 0.00 m | Baro: 101325 Pa")
        t_grid.addWidget(self.lbl_alt, 0, 0)
        t_grid.addWidget(self.lbl_att, 1, 0)
        t_grid.addWidget(self.lbl_pos, 2, 0)
        layout.addWidget(telem_box)

        # Manual PID Gain Tuner (Altitude Z & Roll/Pitch)
        pid_box = QGroupBox("Manual PID Tuning (Live)")
        p_grid = QGridLayout(pid_box)
        self.spin_kp = self._make_spin(self.node.pid_z.kp, self.update_pid)
        self.spin_ki = self._make_spin(self.node.pid_z.ki, self.update_pid)
        self.spin_kd = self._make_spin(self.node.pid_z.kd, self.update_pid)
        p_grid.addWidget(QLabel("Alt Kp:"), 0, 0); p_grid.addWidget(self.spin_kp, 0, 1)
        p_grid.addWidget(QLabel("Alt Ki:"), 0, 2); p_grid.addWidget(self.spin_ki, 0, 3)
        p_grid.addWidget(QLabel("Alt Kd:"), 0, 4); p_grid.addWidget(self.spin_kd, 0, 5)

        self.spin_r_kp = self._make_spin(self.node.pid_roll.kp, self.update_pid)
        self.spin_r_ki = self._make_spin(self.node.pid_roll.ki, self.update_pid)
        self.spin_r_kd = self._make_spin(self.node.pid_roll.kd, self.update_pid)
        p_grid.addWidget(QLabel("Roll Kp:"), 1, 0); p_grid.addWidget(self.spin_r_kp, 1, 1)
        p_grid.addWidget(QLabel("Roll Ki:"), 1, 2); p_grid.addWidget(self.spin_r_ki, 1, 3)
        p_grid.addWidget(QLabel("Roll Kd:"), 1, 4); p_grid.addWidget(self.spin_r_kd, 1, 5)
        layout.addWidget(pid_box)

        # Live Wind Disturbance Controller
        wind_box = QGroupBox("Live Mountain Wind Disturbance")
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
            "Flight Controls (Low Sensitivity):\n"
            "  SPACE : Arm / Disarm Drone\n"
            "  H     : Toggle Wind Hover Hold (locks X, Y, Z against wind)\n"
            "  I / K : Rise / Descend (0.30 m/s)\n"
            "  J / L : Yaw Left / Right (0.45 rad/s)\n"
            "  Q / E : Direct Roll Left (-15°) / Roll Right (+15°)\n"
            "  W / S : Pitch Forward / Back  |  A / D : Strafe Left / Right"
        )
        layout.addWidget(help_lbl)

        self.ui_timer = QTimer()
        self.ui_timer.timeout.connect(self.refresh_ui)
        self.ui_timer.start(50)

    def _make_spin(self, val, cb):
        s = QDoubleSpinBox()
        s.setRange(0.0, 25.0)
        s.setSingleStep(0.1)
        s.setValue(val)
        s.setFocusPolicy(Qt.ClickFocus)
        s.valueChanged.connect(cb)
        return s

    def update_pid(self):
        self.node.pid_z.kp = self.spin_kp.value()
        self.node.pid_z.ki = self.spin_ki.value()
        self.node.pid_z.kd = self.spin_kd.value()

        self.node.pid_roll.kp = self.spin_r_kp.value()
        self.node.pid_roll.ki = self.spin_r_ki.value()
        self.node.pid_roll.kd = self.spin_r_kd.value()
        self.node.pid_pitch.kp = self.spin_r_kp.value()
        self.node.pid_pitch.ki = self.spin_r_ki.value()
        self.node.pid_pitch.kd = self.spin_r_kd.value()

    def apply_wind(self):
        spd = self.spin_wind_spd.value()
        rad = math.radians(self.spin_wind_dir.value())
        wx = spd * math.cos(rad)
        wy = spd * math.sin(rad)
        payload = f"linear_velocity: {{x: {wx:.3f}, y: {wy:.3f}, z: 0.0}}, enable_wind: true"
        subprocess.Popen(
            ["gz", "topic", "-t", "/world/mountain_world/wind", "-m", "gz.msgs.Wind", "-p", payload],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        self.setFocus()

    def toggle_arm(self):
        self.node.armed = not self.node.armed
        if self.node.armed:
            self.node.pid_z.reset()
            self.node.pid_xy.reset()
            self.node.pid_roll.reset()
            self.node.pid_pitch.reset()
            self.node.target_alt = max(0.35, self.node.altitude)
            self.node.hold_x = self.node.pos_x
            self.node.hold_y = self.node.pos_y
            self.btn_arm.setText("DISARM DRONE (Space)")
            self.btn_arm.setStyleSheet("background-color: #c62828; color: white; font-weight: bold; padding: 8px;")
        else:
            self.node.hover_hold = False
            self.btn_arm.setText("ARM DRONE (Space)")
            self.btn_arm.setStyleSheet("background-color: #2e7d32; color: white; font-weight: bold; padding: 8px;")

    def toggle_hover(self):
        if not self.node.armed:
            return
        self.node.hover_hold = not self.node.hover_hold
        if self.node.hover_hold:
            self.node.target_alt = self.node.altitude
            self.node.hold_x = self.node.pos_x
            self.node.hold_y = self.node.pos_y
            self.node.pid_xy.reset()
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
        roll_angle = math.radians(15.0)  # Gentle 15-degree roll command

        if k == Qt.Key_Space:
            self.toggle_arm()
        elif k == Qt.Key_H:
            self.toggle_hover()
        elif k == Qt.Key_W:
            self.node.pilot_vx = v_xy
        elif k == Qt.Key_S:
            self.node.pilot_vx = -v_xy
        elif k == Qt.Key_A:
            self.node.pilot_vy = v_xy
        elif k == Qt.Key_D:
            self.node.pilot_vy = -v_xy
        elif k == Qt.Key_I:
            self.node.pilot_vz = v_z
        elif k == Qt.Key_K:
            self.node.pilot_vz = -v_z
        elif k == Qt.Key_J:
            self.node.pilot_yaw = w_yaw
        elif k == Qt.Key_L:
            self.node.pilot_yaw = -w_yaw
        elif k == Qt.Key_Q:
            self.node.pilot_roll_cmd = -roll_angle
        elif k == Qt.Key_E:
            self.node.pilot_roll_cmd = roll_angle

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        k = event.key()
        if k in (Qt.Key_W, Qt.Key_S):
            self.node.pilot_vx = 0.0
        elif k in (Qt.Key_A, Qt.Key_D):
            self.node.pilot_vy = 0.0
        elif k in (Qt.Key_I, Qt.Key_K):
            self.node.pilot_vz = 0.0
        elif k in (Qt.Key_J, Qt.Key_L):
            self.node.pilot_yaw = 0.0
        elif k in (Qt.Key_Q, Qt.Key_E):
            self.node.pilot_roll_cmd = 0.0

    def refresh_ui(self):
        self.lbl_alt.setText(f"Altitude (Lidar): {self.node.altitude:.2f} m | Target Alt: {self.node.target_alt:.2f} m")
        self.lbl_att.setText(
            f"Roll: {math.degrees(self.node.roll):.1f}° (Tgt: {math.degrees(self.node.pilot_roll_cmd):.1f}°) | "
            f"Pitch: {math.degrees(self.node.pitch):.1f}° | Yaw: {math.degrees(self.node.yaw):.1f}°"
        )
        self.lbl_pos.setText(
            f"Position X: {self.node.pos_x:.2f} m | Y: {self.node.pos_y:.2f} m | Baro: {self.node.pressure:.1f} Pa"
        )


def main():
    rclpy.init()
    node = DroneFlightNode()
    worker = RosWorker(node)
    worker.start()

    app = QApplication(sys.argv)
    win = FlightDashboard(node)
    win.show()
    exit_code = app.exec_()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
