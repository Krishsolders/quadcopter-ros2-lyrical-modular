#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <unistd.h>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace
{

constexpr double kDt = 0.02;  // 50 Hz control loop
constexpr double kHalfPi = 1.5707963267948966;

class DiscretePID
{
public:
  DiscretePID(double kp, double ki, double kd, double limit)
  : kp_(kp), ki_(ki), kd_(kd), limit_(limit)
  {
  }

  void set_gains(double kp, double ki, double kd) noexcept
  {
    kp_.store(kp, std::memory_order_relaxed);
    ki_.store(ki, std::memory_order_relaxed);
    kd_.store(kd, std::memory_order_relaxed);
  }

  void reset() noexcept
  {
    integral_ = 0.0;
    prev_err_ = 0.0;
  }

  double compute(double error, double dt) noexcept
  {
    const double kp = kp_.load(std::memory_order_relaxed);
    const double ki = ki_.load(std::memory_order_relaxed);
    const double kd = kd_.load(std::memory_order_relaxed);

    integral_ = std::clamp(integral_ + error * dt, -limit_, limit_);
    const double derivative = (dt > 0.0) ? ((error - prev_err_) / dt) : 0.0;
    prev_err_ = error;
    return std::clamp(kp * error + ki * integral_ + kd * derivative, -limit_, limit_);
  }

private:
  std::atomic<double> kp_;
  std::atomic<double> ki_;
  std::atomic<double> kd_;
  double limit_;
  double integral_{0.0};
  double prev_err_{0.0};
};

void configure_realtime(const rclcpp::Logger & logger)
{
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    RCLCPP_WARN(
      logger,
      "mlockall() skipped (%s) — run with CAP_IPC_LOCK/root for hard RT page locking.",
      std::strerror(errno));
  } else {
    RCLCPP_INFO(logger, "Memory locked via mlockall(MCL_CURRENT | MCL_FUTURE).");
  }

  // Pin process to CPU core 0 (or last available core) if permitted
  const long nprocs = sysconf(_SC_NPROCESSORS_ONLN);
  if (nprocs > 0) {
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    const int target_core = static_cast<int>(nprocs > 1 ? nprocs - 1 : 0);
    CPU_SET(target_core, &cpuset);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) == 0) {
      RCLCPP_INFO(logger, "CPU affinity pinned to core %d.", target_core);
    } else {
      RCLCPP_WARN(logger, "pthread_setaffinity_np() skipped (%s).", std::strerror(errno));
    }
  }

  struct sched_param sp{};
  sp.sched_priority = 50;
  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0) {
    RCLCPP_INFO(logger, "Real-time SCHED_FIFO priority %d enabled.", sp.sched_priority);
  } else {
    RCLCPP_WARN(
      logger,
      "SCHED_FIFO skipped (%s) — continuing gracefully with standard scheduler.",
      std::strerror(errno));
  }
}

}  // namespace

class PidControllerCpp : public rclcpp::Node
{
public:
  PidControllerCpp()
  : Node("pid_controller_cpp"),
    pid_z_(1.4, 0.25, 0.45, 1.2),
    pid_x_(0.6, 0.05, 0.20, 0.8),
    pid_y_(0.6, 0.05, 0.20, 0.8),
    pid_roll_(4.5, 0.4, 0.35, 2.5),
    pid_pitch_(4.5, 0.4, 0.35, 2.5)
  {
    // Separate callback groups to isolate 200 Hz IMU from 50 Hz control timer
    imu_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sensor_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    control_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions imu_opts;
    imu_opts.callback_group = imu_cb_group_;
    rclcpp::SubscriptionOptions sensor_opts;
    sensor_opts.callback_group = sensor_cb_group_;

    pub_cmd_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    pub_fl_ = create_publisher<std_msgs::msg::Float64>("/prop/front_left/cmd_vel", 10);
    pub_fr_ = create_publisher<std_msgs::msg::Float64>("/prop/front_right/cmd_vel", 10);
    pub_bl_ = create_publisher<std_msgs::msg::Float64>("/prop/Back_left/cmd_vel", 10);
    pub_br_ = create_publisher<std_msgs::msg::Float64>("/prop/Back_right/cmd_vel", 10);

    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", 10,
      std::bind(&PidControllerCpp::imu_cb, this, std::placeholders::_1),
      imu_opts);

    sub_alt_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/altimeter/range", 10,
      std::bind(&PidControllerCpp::alt_cb, this, std::placeholders::_1),
      sensor_opts);

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      std::bind(&PidControllerCpp::odom_cb, this, std::placeholders::_1),
      sensor_opts);

    sub_arm_ = create_subscription<std_msgs::msg::Bool>(
      "/drone/arm", 10,
      std::bind(&PidControllerCpp::arm_cb, this, std::placeholders::_1),
      sensor_opts);

    sub_hover_ = create_subscription<std_msgs::msg::Bool>(
      "/drone/hover_hold", 10,
      std::bind(&PidControllerCpp::hover_cb, this, std::placeholders::_1),
      sensor_opts);

    sub_setpoint_ = create_subscription<geometry_msgs::msg::Twist>(
      "/drone/setpoint", 10,
      std::bind(&PidControllerCpp::setpoint_cb, this, std::placeholders::_1),
      sensor_opts);

    sub_gains_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/drone/pid_gains", 10,
      std::bind(&PidControllerCpp::gains_cb, this, std::placeholders::_1),
      sensor_opts);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&PidControllerCpp::control_loop, this),
      control_cb_group_);

    RCLCPP_INFO(get_logger(), "C++20 PID flight controller active at 50 Hz (lock-free atomics).");
  }

private:
  void imu_cb(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    const double qx = msg->orientation.x;
    const double qy = msg->orientation.y;
    const double qz = msg->orientation.z;
    const double qw = msg->orientation.w;

    const double roll = std::atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy));
    const double sinp = 2.0 * (qw * qy - qz * qx);
    const double pitch = (std::abs(sinp) >= 1.0) ? std::copysign(kHalfPi, sinp) : std::asin(sinp);
    const double yaw = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));

    roll_.store(roll, std::memory_order_relaxed);
    pitch_.store(pitch, std::memory_order_relaxed);
    yaw_.store(yaw, std::memory_order_relaxed);
  }

  void alt_cb(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    if (!msg->ranges.empty() && std::isfinite(msg->ranges[0])) {
      altitude_.store(static_cast<double>(msg->ranges[0]), std::memory_order_relaxed);
    }
  }

  void odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    pos_x_.store(msg->pose.pose.position.x, std::memory_order_relaxed);
    pos_y_.store(msg->pose.pose.position.y, std::memory_order_relaxed);
  }

  void arm_cb(const std_msgs::msg::Bool::SharedPtr msg)
  {
    const bool new_armed = msg->data;
    const bool prev_armed = armed_.exchange(new_armed, std::memory_order_acq_rel);
    if (new_armed && !prev_armed) {
      arm_reset_pending_.store(true, std::memory_order_release);
      RCLCPP_INFO(get_logger(), "ARMED");
    } else if (!new_armed && prev_armed) {
      hover_hold_.store(false, std::memory_order_relaxed);
      RCLCPP_INFO(get_logger(), "DISARMED");
    }
  }

  void hover_cb(const std_msgs::msg::Bool::SharedPtr msg)
  {
    const bool new_hover = msg->data && armed_.load(std::memory_order_acquire);
    const bool prev_hover = hover_hold_.exchange(new_hover, std::memory_order_acq_rel);
    if (new_hover && !prev_hover) {
      hover_reset_pending_.store(true, std::memory_order_release);
      RCLCPP_INFO(get_logger(), "HOVER HOLD ON");
    }
  }

  void setpoint_cb(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    pilot_vx_.store(msg->linear.x, std::memory_order_relaxed);
    pilot_vy_.store(msg->linear.y, std::memory_order_relaxed);
    pilot_vz_.store(msg->linear.z, std::memory_order_relaxed);
    pilot_roll_cmd_.store(msg->angular.x, std::memory_order_relaxed);
    pilot_yaw_.store(msg->angular.z, std::memory_order_relaxed);
  }

  void gains_cb(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    if (msg->data.size() < 6) {
      return;
    }
    pid_z_.set_gains(msg->data[0], msg->data[1], msg->data[2]);
    pid_roll_.set_gains(msg->data[3], msg->data[4], msg->data[5]);
    pid_pitch_.set_gains(msg->data[3], msg->data[4], msg->data[5]);
  }

  void publish_props(double fl, double fr, double bl, double br)
  {
    std_msgs::msg::Float64 m;
    m.data = fl;
    pub_fl_->publish(m);
    m.data = fr;
    pub_fr_->publish(m);
    m.data = bl;
    pub_bl_->publish(m);
    m.data = br;
    pub_br_->publish(m);
  }

  void control_loop()
  {
    geometry_msgs::msg::Twist twist;
    if (!armed_.load(std::memory_order_acquire)) {
      pub_cmd_->publish(twist);
      publish_props(0.0, 0.0, 0.0, 0.0);
      return;
    }

    const double roll = roll_.load(std::memory_order_relaxed);
    const double pitch = pitch_.load(std::memory_order_relaxed);
    const double yaw = yaw_.load(std::memory_order_relaxed);
    const double altitude = altitude_.load(std::memory_order_relaxed);
    const double pos_x = pos_x_.load(std::memory_order_relaxed);
    const double pos_y = pos_y_.load(std::memory_order_relaxed);

    if (arm_reset_pending_.exchange(false, std::memory_order_acq_rel)) {
      pid_z_.reset();
      pid_x_.reset();
      pid_y_.reset();
      pid_roll_.reset();
      pid_pitch_.reset();
      target_alt_ = std::max(0.35, altitude);
      hold_x_ = pos_x;
      hold_y_ = pos_y;
    }

    if (hover_reset_pending_.exchange(false, std::memory_order_acq_rel)) {
      target_alt_ = altitude;
      hold_x_ = pos_x;
      hold_y_ = pos_y;
      pid_x_.reset();
      pid_y_.reset();
    }

    const double pvx = pilot_vx_.load(std::memory_order_relaxed);
    const double pvy = pilot_vy_.load(std::memory_order_relaxed);
    const double pvz = pilot_vz_.load(std::memory_order_relaxed);
    const double pyaw = pilot_yaw_.load(std::memory_order_relaxed);
    const double proll = pilot_roll_cmd_.load(std::memory_order_relaxed);
    const bool hover_hold = hover_hold_.load(std::memory_order_relaxed);

    // 1. Altitude loop
    double vz_cmd = 0.0;
    if (std::abs(pvz) > 0.01) {
      target_alt_ = std::clamp(target_alt_ + pvz * kDt, 0.0, 40.0);
      vz_cmd = pvz;
    } else {
      vz_cmd = pid_z_.compute(target_alt_ - altitude, kDt);
    }

    // 2. Horizontal velocity + roll lateral drift vs hover hold
    const double roll_lateral_vy = -std::sin(roll) * 1.2;
    double vx_cmd = 0.0;
    double vy_cmd = 0.0;
    if (std::abs(pvx) > 0.01 || std::abs(pvy) > 0.01 || std::abs(proll) > 0.01) {
      hold_x_ = pos_x;
      hold_y_ = pos_y;
      vx_cmd = pvx;
      vy_cmd = pvy + roll_lateral_vy;
    } else if (hover_hold) {
      const double err_x = hold_x_ - pos_x;
      const double err_y = hold_y_ - pos_y;
      const double cy = std::cos(yaw);
      const double sy = std::sin(yaw);
      vx_cmd = pid_x_.compute(err_x * cy + err_y * sy, kDt);
      vy_cmd = pid_y_.compute(-err_x * sy + err_y * cy, kDt);
    }

    // 3. Attitude auto-level + direct roll command
    const double target_roll = (std::abs(proll) > 0.001) ? proll : (-pvy * 0.22);
    const double target_pitch = vx_cmd * 0.22;
    const double wx_cmd = pid_roll_.compute(target_roll - roll, kDt);
    const double wy_cmd = pid_pitch_.compute(target_pitch - pitch, kDt);

    twist.linear.x = vx_cmd;
    twist.linear.y = vy_cmd;
    twist.linear.z = vz_cmd;
    twist.angular.x = wx_cmd;
    twist.angular.y = wy_cmd;
    twist.angular.z = pyaw;
    pub_cmd_->publish(twist);

    // 4. Differential rotor mixer
    const double base_rpm = 45.0 + vz_cmd * 15.0;
    publish_props(
      std::max(15.0, base_rpm - wy_cmd * 3.0 + wx_cmd * 3.0),
      std::max(15.0, base_rpm - wy_cmd * 3.0 - wx_cmd * 3.0),
      std::max(15.0, base_rpm + wy_cmd * 3.0 + wx_cmd * 3.0),
      std::max(15.0, base_rpm + wy_cmd * 3.0 - wx_cmd * 3.0));
  }

  // Lock-free atomic state shared across executor threads
  std::atomic<double> roll_{0.0};
  std::atomic<double> pitch_{0.0};
  std::atomic<double> yaw_{0.0};
  std::atomic<double> altitude_{0.0};
  std::atomic<double> pos_x_{0.0};
  std::atomic<double> pos_y_{0.0};

  std::atomic<bool> armed_{false};
  std::atomic<bool> hover_hold_{false};
  std::atomic<bool> arm_reset_pending_{false};
  std::atomic<bool> hover_reset_pending_{false};

  std::atomic<double> pilot_vx_{0.0};
  std::atomic<double> pilot_vy_{0.0};
  std::atomic<double> pilot_vz_{0.0};
  std::atomic<double> pilot_yaw_{0.0};
  std::atomic<double> pilot_roll_cmd_{0.0};

  // Control-thread-only state
  double target_alt_{0.0};
  double hold_x_{0.0};
  double hold_y_{0.0};

  DiscretePID pid_z_;
  DiscretePID pid_x_;
  DiscretePID pid_y_;
  DiscretePID pid_roll_;
  DiscretePID pid_pitch_;

  rclcpp::CallbackGroup::SharedPtr imu_cb_group_;
  rclcpp::CallbackGroup::SharedPtr sensor_cb_group_;
  rclcpp::CallbackGroup::SharedPtr control_cb_group_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_fl_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_fr_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_bl_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_br_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_alt_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_arm_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_hover_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_setpoint_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_gains_;

  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PidControllerCpp>();
  configure_realtime(node->get_logger());

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
