import sys
import termios
import tty
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Range
import math

KEY_MAPPINGS = {
    'w': (1.0, 0.0, 0.0, 0.0),    # Forward
    's': (-1.0, 0.0, 0.0, 0.0),   # Backward
    'a': (0.0, 1.0, 0.0, 0.0),    # Left strafe
    'd': (0.0, -1.0, 0.0, 0.0),   # Right strafe
    'i': (0.0, 0.0, 1.0, 0.0),    # Climb Up
    'k': (0.0, 0.0, -1.0, 0.0),   # Descend Down
    'j': (0.0, 0.0, 0.0, 1.0),    # Yaw Left
    'l': (0.0, 0.0, 0.0, -1.0),   # Yaw Right
    ' ': (0.0, 0.0, 0.0, 0.0)     # Hover / Brake
}

class DroneFlightMonitor(Node):
    def __init__(self):
        super().__init__('drone_flight_monitor')
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Subscriptions for telemetry
        self.sub_odom = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.sub_imu = self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.sub_alt = self.create_subscription(Range, '/altimeter/range', self.alt_callback, 10)

        self.altitude = 0.0
        self.speed = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

    def alt_callback(self, msg):
        self.altitude = msg.range

    def odom_callback(self, msg):
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        vz = msg.twist.twist.linear.z
        self.speed = math.sqrt(vx**2 + vy**2 + vz**2)

    def imu_callback(self, msg):
        # Quaternion to Euler conversion
        q = msg.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp) * 180.0 / math.pi

    def send_cmd(self, vx, vy, vz, wz):
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.linear.z = vz
        msg.angular.z = wz
        self.pub_cmd.publish(msg)

    def print_telemetry(self):
        print(f"\r[TELEMETRY] Alt: {self.altitude:.2f} m | Ground Speed: {self.speed:.2f} m/s | Yaw: {self.yaw:.1f}° ", end='', flush=True)

def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main():
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = DroneFlightMonitor()

    print("\n--- Drone Flight Teleop Controls ---")
    print("  [W / S] Forward / Back")
    print("  [A / D] Strafe Left / Right")
    print("  [I / K] Climb / Descend (Altitude)")
    print("  [J / L] Rotate Yaw Left / Right")
    print("  [SPACE] Hover")
    print("  [Ctrl+C] Exit\n")

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            node.print_telemetry()
            
            # Non-blocking terminal check could be added, or pass key via spin
            key = get_key(settings)
            if key in KEY_MAPPINGS:
                cmd = KEY_MAPPINGS[key]
                node.send_cmd(*cmd)
            elif key == '\x03':  # Ctrl+C
                break
    finally:
        node.send_cmd(0.0, 0.0, 0.0, 0.0)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
