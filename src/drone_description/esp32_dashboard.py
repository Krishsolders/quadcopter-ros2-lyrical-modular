#!/usr/bin/env python3
import sys
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from PyQt5.QtWidgets import QApplication, QMainWindow, QWidget, QVBoxLayout, QLabel, QGroupBox
from PyQt5.QtCore import QThread, pyqtSignal
from PyQt5.QtGui import QFont

class RosWorker(QThread):
    imu_signal = pyqtSignal(float, float, float, float, float, float, float, float)

    def __init__(self, node: Node):
        super().__init__()
        self.node = node
        self.running = True
        self.sub = self.node.create_subscription(Imu, '/esp32/imu/data', self.callback, 10)

    def callback(self, msg: Imu):
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        gx = msg.angular_velocity.x
        gy = msg.angular_velocity.y
        gz = msg.angular_velocity.z

        q = msg.orientation
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.degrees(math.copysign(90.0, sinp)) if abs(sinp) >= 1.0 else math.degrees(math.asin(sinp))

        self.imu_signal.emit(ax, ay, az, gx, gy, gz, roll, pitch)

    def run(self):
        while self.running and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def stop(self):
        self.running = False
        self.wait()

class PhysicalIMUDashboard(QMainWindow):
    def __init__(self, node: Node):
        super().__init__()
        self.node = node
        self.setWindowTitle("ESP32 MPU-9250 Physical Sensor Monitor")
        self.resize(520, 320)

        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)

        box = QGroupBox("Physical Hardware Telemetry (ESP32 WiFi)")
        vbox = QVBoxLayout()
        fnt = QFont("Monospace", 12, QFont.Bold)

        self.lbl_acc = QLabel("Accel: X: 0.00  Y: 0.00  Z: 0.00 m/s²")
        self.lbl_acc.setFont(fnt)
        self.lbl_acc.setStyleSheet("color: #00AAFF;")

        self.lbl_gyro = QLabel("Gyro:  X: 0.00  Y: 0.00  Z: 0.00 rad/s")
        self.lbl_gyro.setFont(fnt)
        self.lbl_gyro.setStyleSheet("color: #00FF66;")

        self.lbl_rot = QLabel("Roll: 0.0° | Pitch: 0.0°")
        self.lbl_rot.setFont(fnt)
        self.lbl_rot.setStyleSheet("color: #FFAA00;")

        vbox.addWidget(self.lbl_acc)
        vbox.addWidget(self.lbl_gyro)
        vbox.addWidget(self.lbl_rot)
        box.setLayout(vbox)
        layout.addWidget(box)

        self.worker = RosWorker(self.node)
        self.worker.imu_signal.connect(self.update_labels)
        self.worker.start()

    def update_labels(self, ax, ay, az, gx, gy, gz, roll, pitch):
        self.lbl_acc.setText(f"Accel: X:{ax:5.2f} Y:{ay:5.2f} Z:{az:5.2f} m/s²")
        self.lbl_gyro.setText(f"Gyro:  X:{gx:5.2f} Y:{gy:5.2f} Z:{gz:5.2f} rad/s")
        self.lbl_rot.setText(f"Roll: {roll:5.1f}° | Pitch: {pitch:5.1f}°")

    def closeEvent(self, event):
        self.worker.stop()
        event.accept()

def main():
    rclpy.init()
    node = Node('physical_imu_gui')
    app = QApplication(sys.argv)
    gui = PhysicalIMUDashboard(node)
    gui.show()
    code = app.exec_()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)

if __name__ == '__main__':
    main()
