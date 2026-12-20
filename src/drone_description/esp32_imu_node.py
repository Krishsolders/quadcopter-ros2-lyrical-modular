#!/usr/bin/env python3
import glob
import json
import math
import time
import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

class ESP32SerialImuNode(Node):
    def __init__(self):
        super().__init__('esp32_imu_node')
        self.pub = self.create_publisher(Imu, '/esp32/imu/data', 10)
        self.ser = None
        self.connect_serial()
        self.timer = self.create_timer(0.01, self.read_serial)

    def connect_serial(self):
        ports = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
        for port in ports:
            try:
                self.ser = serial.Serial(port, 115200, timeout=0.05)
                self.ser.reset_input_buffer()
                self.get_logger().info(f"Connected to ESP32 on {port}")
                return True
            except serial.SerialException:
                continue
        self.ser = None
        return False

    def read_serial(self):
        if self.ser is None or not self.ser.is_open:
            self.connect_serial()
            return

        try:
            while self.ser.in_waiting:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not line.startswith('{') or not line.endswith('}'):
                    continue
                d = json.loads(line)
                ax, ay, az = d['ax'], d['ay'], d['az']
                gx, gy, gz = d['gx'], d['gy'], d['gz']

                roll = math.atan2(ay, az)
                pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2))

                msg = Imu()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = "esp32_imu_link"
                msg.linear_acceleration.x = ax * 9.80665
                msg.linear_acceleration.y = ay * 9.80665
                msg.linear_acceleration.z = az * 9.80665
                msg.angular_velocity.x = math.radians(gx)
                msg.angular_velocity.y = math.radians(gy)
                msg.angular_velocity.z = math.radians(gz)

                cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
                cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
                msg.orientation.w = cr * cp
                msg.orientation.x = sr * cp
                msg.orientation.y = cr * sp
                msg.orientation.z = -sr * sp

                self.pub.publish(msg)
        except (serial.SerialException, OSError):
            self.get_logger().warn("USB serial disconnected. Reconnecting...")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        except (json.JSONDecodeError, KeyError, ValueError):
            pass

def main():
    rclpy.init()
    node = ESP32SerialImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
