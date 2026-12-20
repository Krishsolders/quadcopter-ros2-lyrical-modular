#!/usr/bin/env python3
import sys
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, 
    QHBoxLayout, QGridLayout, QLabel, QPushButton, QGroupBox
)
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QFont

class DroneDashboard(QMainWindow):
    def __init__(self, node: Node):
        super().__init__()
        self.node = node

        self.setWindowTitle("Drone Flight Control & Telemetry Dashboard")
        self.resize(750, 480)

        # Telemetry State
        self.altitude = 0.0
        self.speed = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

        # ROS 2 Pub/Sub created via self.node
        self.pub_cmd = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.sub_odom = self.node.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.sub_imu = self.node.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.sub_alt = self.node.create_subscription(LaserScan, '/altimeter/range', self.alt_callback, 10)

        self.init_ui()

        # Spin ROS node inside Qt event loop at 50 Hz
        self.ros_timer = QTimer(self)
        self.ros_timer.timeout.connect(self.ros_spin_step)
        self.ros_timer.start(20)

    def init_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)

        # ---------------- Telemetry Panel ----------------
        telemetry_box = QGroupBox("Live Flight Telemetry")
        telemetry_layout = QVBoxLayout()
        
        font_data = QFont("Monospace", 14, QFont.Bold)

        self.lbl_alt = QLabel("Altitude: 0.00 m")
        self.lbl_alt.setFont(font_data)
        self.lbl_alt.setStyleSheet("color: #00AAFF;")

        self.lbl_speed = QLabel("Ground Speed: 0.00 m/s")
        self.lbl_speed.setFont(font_data)
        self.lbl_speed.setStyleSheet("color: #00FF66;")

        self.lbl_yaw = QLabel("Yaw (Heading): 0.0°")
        self.lbl_yaw.setFont(font_data)
        self.lbl_yaw.setStyleSheet("color: #FFAA00;")

        self.lbl_tilt = QLabel("Roll: 0.0° | Pitch: 0.0°")
        self.lbl_tilt.setFont(font_data)
        self.lbl_tilt.setStyleSheet("color: #FF5555;")

        telemetry_layout.addWidget(self.lbl_alt)
        telemetry_layout.addWidget(self.lbl_speed)
        telemetry_layout.addWidget(self.lbl_yaw)
        telemetry_layout.addWidget(self.lbl_tilt)
        telemetry_layout.addStretch()
        telemetry_box.setLayout(telemetry_layout)

        # ---------------- Control Panel ----------------
        controls_box = QGroupBox("Flight Control Pad (Click or W/A/S/D/I/K/J/L/Space)")
        controls_layout = QGridLayout()

        btn_fwd = QPushButton("Forward (W)")
        btn_back = QPushButton("Back (S)")
        btn_left = QPushButton("Strafe Left (A)")
        btn_right = QPushButton("Strafe Right (D)")
        btn_up = QPushButton("Climb Up (I)")
        btn_down = QPushButton("Descend (K)")
        btn_yaw_l = QPushButton("Yaw Left (J)")
        btn_yaw_r = QPushButton("Yaw Right (L)")
        btn_stop = QPushButton("HOVER / STOP (Space)")

        btn_stop.setStyleSheet("background-color: #AA2222; color: white; font-weight: bold; padding: 12px;")

        # Hook button signals
        btn_fwd.clicked.connect(lambda: self.send_cmd(1.0, 0.0, 0.0, 0.0))
        btn_back.clicked.connect(lambda: self.send_cmd(-1.0, 0.0, 0.0, 0.0))
        btn_left.clicked.connect(lambda: self.send_cmd(0.0, 1.0, 0.0, 0.0))
        btn_right.clicked.connect(lambda: self.send_cmd(0.0, -1.0, 0.0, 0.0))
        btn_up.clicked.connect(lambda: self.send_cmd(0.0, 0.0, 1.0, 0.0))
        btn_down.clicked.connect(lambda: self.send_cmd(0.0, 0.0, -1.0, 0.0))
        btn_yaw_l.clicked.connect(lambda: self.send_cmd(0.0, 0.0, 0.0, 1.0))
        btn_yaw_r.clicked.connect(lambda: self.send_cmd(0.0, 0.0, 0.0, -1.0))
        btn_stop.clicked.connect(lambda: self.send_cmd(0.0, 0.0, 0.0, 0.0))

        # Grid placement
        controls_layout.addWidget(btn_up, 0, 1)
        controls_layout.addWidget(btn_fwd, 1, 1)
        controls_layout.addWidget(btn_left, 2, 0)
        controls_layout.addWidget(btn_stop, 2, 1)
        controls_layout.addWidget(btn_right, 2, 2)
        controls_layout.addWidget(btn_back, 3, 1)
        controls_layout.addWidget(btn_down, 4, 1)
        controls_layout.addWidget(btn_yaw_l, 2, 3)
        controls_layout.addWidget(btn_yaw_r, 2, 4)

        controls_box.setLayout(controls_layout)

        main_layout.addWidget(telemetry_box, 1)
        main_layout.addWidget(controls_box, 1)

    def keyPressEvent(self, event):
        key = event.key()
        if key == Qt.Key_W:
            self.send_cmd(1.0, 0.0, 0.0, 0.0)
        elif key == Qt.Key_S:
            self.send_cmd(-1.0, 0.0, 0.0, 0.0)
        elif key == Qt.Key_A:
            self.send_cmd(0.0, 1.0, 0.0, 0.0)
        elif key == Qt.Key_D:
            self.send_cmd(0.0, -1.0, 0.0, 0.0)
        elif key == Qt.Key_I:
            self.send_cmd(0.0, 0.0, 1.0, 0.0)
        elif key == Qt.Key_K:
            self.send_cmd(0.0, 0.0, -1.0, 0.0)
        elif key == Qt.Key_J:
            self.send_cmd(0.0, 0.0, 0.0, 1.0)
        elif key == Qt.Key_L:
            self.send_cmd(0.0, 0.0, 0.0, -1.0)
        elif key == Qt.Key_Space:
            self.send_cmd(0.0, 0.0, 0.0, 0.0)

    def send_cmd(self, vx, vy, vz, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.linear.z = float(vz)
        msg.angular.z = float(wz)
        self.pub_cmd.publish(msg)

    def alt_callback(self, msg):
        if msg.ranges and len(msg.ranges) > 0:
            val = msg.ranges[0]
            if not math.isinf(val) and not math.isnan(val):
                self.altitude = val
                self.lbl_alt.setText(f"Altitude: {self.altitude:.2f} m")

    def odom_callback(self, msg):
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        vz = msg.twist.twist.linear.z
        self.speed = math.sqrt(vx**2 + vy**2 + vz**2)
        self.lbl_speed.setText(f"Ground Speed: {self.speed:.2f} m/s")

    def imu_callback(self, msg):
        q = msg.orientation
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
        self.roll = math.atan2(sinr_cosp, cosr_cosp) * 180.0 / math.pi

        sinp = 2 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1:
            self.pitch = math.copysign(90.0, sinp)
        else:
            self.pitch = math.asin(sinp) * 180.0 / math.pi

        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp) * 180.0 / math.pi

        self.lbl_yaw.setText(f"Yaw (Heading): {self.yaw:.1f}°")
        self.lbl_tilt.setText(f"Roll: {self.roll:.1f}° | Pitch: {self.pitch:.1f}°")

    def ros_spin_step(self):
        rclpy.spin_once(self.node, timeout_sec=0)

def main():
    rclpy.init()
    node = Node('drone_dashboard_gui')
    app = QApplication(sys.argv)
    gui = DroneDashboard(node)
    gui.show()
    exit_code = app.exec_()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)

if __name__ == '__main__':
    main()
