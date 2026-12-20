#!/usr/bin/env python3
"""Standalone Python (rclpy) 50 Hz discrete PID flight controller node."""

import math
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float64, Float64MultiArray


class PID:
    def __init__(self, kp: float, ki: float, kd: float, limit: float = 1.5):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit
        self.integral = 0.0
        self.prev_err = 0.0

    def reset(self):
        self.integral = 0.0
        self.prev_err = 0.0

    def compute(self, error: float, dt: float) -> float:
        self.integral = max(-self.limit, min(self.limit, self.integral + error * dt))
        derivative = (error - self.prev_err) / dt if dt > 0.0 else 0.0
        self.prev_err = error
        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(-self.limit, min(self.limit, out))


class PidControllerPy(Node):
    def __init__(self):
        super().__init__("pid_controller_py")

        # Actuation publishers
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_fl = self.create_publisher(Float64, "/prop/front_left/cmd_vel", 10)
        self.pub_fr = self.create_publisher(Float64, "/prop/front_right/cmd_vel", 10)
        self.pub_bl = self.create_publisher(Float64, "/prop/Back_left/cmd_vel", 10)
        self.pub_br = self.create_publisher(Float64, "/prop/Back_right/cmd_vel", 10)

        # Sensor subscriptions
        self.create_subscription(Imu, "/imu/data", self.imu_cb, 10)
        self.create_subscription(LaserScan, "/altimeter/range", self.alt_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)

        # GCS command subscriptions
        self.create_subscription(Bool, "/drone/arm", self.arm_cb, 10)
        self.create_subscription(Bool, "/drone/hover_hold", self.hover_cb, 10)
        self.create_subscription(Twist, "/drone/setpoint", self.setpoint_cb, 10)
        self.create_subscription(Float64MultiArray, "/drone/pid_gains", self.gains_cb, 10)

        # Sensor states
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.altitude = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0

        # Flight states
        self.armed = False
        self.hover_hold = False
        self.target_alt = 0.0
        self.hold_x = 0.0
        self.hold_y = 0.0

        # Pilot setpoints
        self.pilot_vx = 0.0
        self.pilot_vy = 0.0
        self.pilot_vz = 0.0
        self.pilot_yaw = 0.0
        self.pilot_roll_cmd = 0.0

        # Discrete PID controllers
        self.pid_z = PID(kp=1.4, ki=0.25, kd=0.45, limit=1.2)
        self.pid_x = PID(kp=0.6, ki=0.05, kd=0.20, limit=0.8)
        self.pid_y = PID(kp=0.6, ki=0.05, kd=0.20, limit=0.8)
        self.pid_roll = PID(kp=4.5, ki=0.4, kd=0.35, limit=2.5)
        self.pid_pitch = PID(kp=4.5, ki=0.4, kd=0.35, limit=2.5)

        self.dt = 0.02  # 50 Hz
        self.create_timer(self.dt, self.control_loop)
        self.get_logger().info("Python PID flight controller active at 50 Hz (rclpy).")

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

    def arm_cb(self, msg: Bool):
        new_armed = bool(msg.data)
        if new_armed and not self.armed:
            self.pid_z.reset()
            self.pid_x.reset()
            self.pid_y.reset()
            self.pid_roll.reset()
            self.pid_pitch.reset()
            self.target_alt = max(0.35, self.altitude)
            self.hold_x = self.pos_x
            self.hold_y = self.pos_y
            self.get_logger().info(f"ARMED — target_alt={self.target_alt:.2f} m")
        elif not new_armed and self.armed:
            self.hover_hold = False
            self.get_logger().info("DISARMED")
        self.armed = new_armed

    def hover_cb(self, msg: Bool):
        new_hover = bool(msg.data) and self.armed
        if new_hover and not self.hover_hold:
            self.target_alt = self.altitude
            self.hold_x = self.pos_x
            self.hold_y = self.pos_y
            self.pid_x.reset()
            self.pid_y.reset()
            self.get_logger().info(
                f"HOVER HOLD ON — ({self.hold_x:.2f}, {self.hold_y:.2f}, {self.target_alt:.2f})"
            )
        self.hover_hold = new_hover

    def setpoint_cb(self, msg: Twist):
        self.pilot_vx = msg.linear.x
        self.pilot_vy = msg.linear.y
        self.pilot_vz = msg.linear.z
        self.pilot_roll_cmd = msg.angular.x
        self.pilot_yaw = msg.angular.z

    def gains_cb(self, msg: Float64MultiArray):
        if len(msg.data) < 6:
            return
        self.pid_z.kp, self.pid_z.ki, self.pid_z.kd = msg.data[0], msg.data[1], msg.data[2]
        lvl_kp, lvl_ki, lvl_kd = msg.data[3], msg.data[4], msg.data[5]
        self.pid_roll.kp, self.pid_roll.ki, self.pid_roll.kd = lvl_kp, lvl_ki, lvl_kd
        self.pid_pitch.kp, self.pid_pitch.ki, self.pid_pitch.kd = lvl_kp, lvl_ki, lvl_kd

    def _publish_props(self, fl: float, fr: float, bl: float, br: float):
        for pub, val in (
            (self.pub_fl, fl),
            (self.pub_fr, fr),
            (self.pub_bl, bl),
            (self.pub_br, br),
        ):
            m = Float64()
            m.data = float(val)
            pub.publish(m)

    def control_loop(self):
        twist = Twist()
        if not self.armed:
            self.pub_cmd.publish(twist)
            self._publish_props(0.0, 0.0, 0.0, 0.0)
            return

        # 1. Altitude PID loop
        if abs(self.pilot_vz) > 0.01:
            self.target_alt = max(0.0, min(40.0, self.target_alt + self.pilot_vz * self.dt))
            vz_cmd = self.pilot_vz
        else:
            vz_cmd = self.pid_z.compute(self.target_alt - self.altitude, self.dt)

        # 2. Horizontal velocity + roll lateral drift / wind hover hold
        roll_lateral_vy = -math.sin(self.roll) * 1.2
        if abs(self.pilot_vx) > 0.01 or abs(self.pilot_vy) > 0.01 or abs(self.pilot_roll_cmd) > 0.01:
            self.hold_x = self.pos_x
            self.hold_y = self.pos_y
            vx_cmd = self.pilot_vx
            vy_cmd = self.pilot_vy + roll_lateral_vy
        elif self.hover_hold:
            err_x = self.hold_x - self.pos_x
            err_y = self.hold_y - self.pos_y
            cy = math.cos(self.yaw)
            sy = math.sin(self.yaw)
            vx_cmd = self.pid_x.compute(err_x * cy + err_y * sy, self.dt)
            vy_cmd = self.pid_y.compute(-err_x * sy + err_y * cy, self.dt)
        else:
            vx_cmd = 0.0
            vy_cmd = 0.0

        # 3. Attitude PID tracking (auto-level + direct roll command)
        target_roll = self.pilot_roll_cmd if abs(self.pilot_roll_cmd) > 0.001 else (-self.pilot_vy * 0.22)
        target_pitch = vx_cmd * 0.22
        wx_cmd = self.pid_roll.compute(target_roll - self.roll, self.dt)
        wy_cmd = self.pid_pitch.compute(target_pitch - self.pitch, self.dt)

        twist.linear.x = float(vx_cmd)
        twist.linear.y = float(vy_cmd)
        twist.linear.z = float(vz_cmd)
        twist.angular.x = float(wx_cmd)
        twist.angular.y = float(wy_cmd)
        twist.angular.z = float(self.pilot_yaw)
        self.pub_cmd.publish(twist)

        # 4. Differential quadcopter rotor mixer
        base_rpm = 45.0 + vz_cmd * 15.0
        self._publish_props(
            max(15.0, base_rpm - wy_cmd * 3.0 + wx_cmd * 3.0),
            max(15.0, base_rpm - wy_cmd * 3.0 - wx_cmd * 3.0),
            max(15.0, base_rpm + wy_cmd * 3.0 + wx_cmd * 3.0),
            max(15.0, base_rpm + wy_cmd * 3.0 - wx_cmd * 3.0),
        )


def main(args=None):
    rclpy.init(args=args)
    node = PidControllerPy()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
