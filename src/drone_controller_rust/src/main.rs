//! Standalone Rust (`rclrs`) 50 Hz discrete PID flight controller node.
//! Runs the 50 Hz control loop on a dedicated `std::thread` with lock-free atomics.

mod ros_msgs;

use std::f64::consts::FRAC_PI_2;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use rclrs::{Context, CreateBasicExecutor, RclrsError, SpinOptions};
use ros_msgs::{Bool, Float64, Float64MultiArray, Imu, LaserScan, Odometry, Twist};

const DT: f64 = 0.02; // 50 Hz control loop

#[inline]
fn store_f64(a: &AtomicU64, v: f64) {
    a.store(v.to_bits(), Ordering::Relaxed);
}

#[inline]
fn load_f64(a: &AtomicU64) -> f64 {
    f64::from_bits(a.load(Ordering::Relaxed))
}

struct AtomicPidGains {
    kp: AtomicU64,
    ki: AtomicU64,
    kd: AtomicU64,
}

impl AtomicPidGains {
    fn new(kp: f64, ki: f64, kd: f64) -> Self {
        Self {
            kp: AtomicU64::new(kp.to_bits()),
            ki: AtomicU64::new(ki.to_bits()),
            kd: AtomicU64::new(kd.to_bits()),
        }
    }

    fn set(&self, kp: f64, ki: f64, kd: f64) {
        store_f64(&self.kp, kp);
        store_f64(&self.ki, ki);
        store_f64(&self.kd, kd);
    }

    fn get(&self) -> (f64, f64, f64) {
        (load_f64(&self.kp), load_f64(&self.ki), load_f64(&self.kd))
    }
}

struct DiscretePid {
    limit: f64,
    integral: f64,
    prev_err: f64,
}

impl DiscretePid {
    fn new(limit: f64) -> Self {
        Self {
            limit,
            integral: 0.0,
            prev_err: 0.0,
        }
    }

    fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_err = 0.0;
    }

    fn compute(&mut self, kp: f64, ki: f64, kd: f64, error: f64, dt: f64) -> f64 {
        self.integral = (self.integral + error * dt).clamp(-self.limit, self.limit);
        let derivative = if dt > 0.0 {
            (error - self.prev_err) / dt
        } else {
            0.0
        };
        self.prev_err = error;
        (kp * error + ki * self.integral + kd * derivative).clamp(-self.limit, self.limit)
    }
}

struct SharedState {
    // Sensor states
    roll: AtomicU64,
    pitch: AtomicU64,
    yaw: AtomicU64,
    altitude: AtomicU64,
    pos_x: AtomicU64,
    pos_y: AtomicU64,

    // Mode flags
    armed: AtomicBool,
    hover_hold: AtomicBool,
    arm_reset_pending: AtomicBool,
    hover_reset_pending: AtomicBool,

    // Pilot setpoints
    pilot_vx: AtomicU64,
    pilot_vy: AtomicU64,
    pilot_vz: AtomicU64,
    pilot_yaw: AtomicU64,
    pilot_roll_cmd: AtomicU64,

    // Live-tunable PID gains
    gains_z: AtomicPidGains,
    gains_level: AtomicPidGains,

    // Thread lifecycle
    running: AtomicBool,
}

impl SharedState {
    fn new() -> Self {
        Self {
            roll: AtomicU64::new(0.0_f64.to_bits()),
            pitch: AtomicU64::new(0.0_f64.to_bits()),
            yaw: AtomicU64::new(0.0_f64.to_bits()),
            altitude: AtomicU64::new(0.0_f64.to_bits()),
            pos_x: AtomicU64::new(0.0_f64.to_bits()),
            pos_y: AtomicU64::new(0.0_f64.to_bits()),
            armed: AtomicBool::new(false),
            hover_hold: AtomicBool::new(false),
            arm_reset_pending: AtomicBool::new(false),
            hover_reset_pending: AtomicBool::new(false),
            pilot_vx: AtomicU64::new(0.0_f64.to_bits()),
            pilot_vy: AtomicU64::new(0.0_f64.to_bits()),
            pilot_vz: AtomicU64::new(0.0_f64.to_bits()),
            pilot_yaw: AtomicU64::new(0.0_f64.to_bits()),
            pilot_roll_cmd: AtomicU64::new(0.0_f64.to_bits()),
            gains_z: AtomicPidGains::new(1.4, 0.25, 0.45),
            gains_level: AtomicPidGains::new(4.5, 0.4, 0.35),
            running: AtomicBool::new(true),
        }
    }
}

fn main() -> Result<(), RclrsError> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("pid_controller_rust")?;

    let state = Arc::new(SharedState::new());

    // Actuation publishers
    let pub_cmd = node.create_publisher::<Twist>("/cmd_vel")?;
    let pub_fl = node.create_publisher::<Float64>("/prop/front_left/cmd_vel")?;
    let pub_fr = node.create_publisher::<Float64>("/prop/front_right/cmd_vel")?;
    let pub_bl = node.create_publisher::<Float64>("/prop/Back_left/cmd_vel")?;
    let pub_br = node.create_publisher::<Float64>("/prop/Back_right/cmd_vel")?;

    // Sensor subscriptions (keep guards alive until main exits)
    let st = Arc::clone(&state);
    let _sub_imu = node.create_subscription::<Imu, _>("/imu/data", move |msg: Imu| {
        let qx = msg.orientation.x;
        let qy = msg.orientation.y;
        let qz = msg.orientation.z;
        let qw = msg.orientation.w;

        let roll = (2.0 * (qw * qx + qy * qz)).atan2(1.0 - 2.0 * (qx * qx + qy * qy));
        let sinp = 2.0 * (qw * qy - qz * qx);
        let pitch = if sinp.abs() >= 1.0 {
            FRAC_PI_2.copysign(sinp)
        } else {
            sinp.asin()
        };
        let yaw = (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz));

        store_f64(&st.roll, roll);
        store_f64(&st.pitch, pitch);
        store_f64(&st.yaw, yaw);
    })?;

    let st = Arc::clone(&state);
    let _sub_alt =
        node.create_subscription::<LaserScan, _>("/altimeter/range", move |msg: LaserScan| {
            let slice = msg.ranges.as_slice();
            if let Some(&r) = slice.first() {
                if r.is_finite() {
                    store_f64(&st.altitude, f64::from(r));
                }
            }
        })?;

    let st = Arc::clone(&state);
    let _sub_odom = node.create_subscription::<Odometry, _>("/odom", move |msg: Odometry| {
        store_f64(&st.pos_x, msg.pose.pose.position.x);
        store_f64(&st.pos_y, msg.pose.pose.position.y);
    })?;

    // GCS command subscriptions
    let st = Arc::clone(&state);
    let _sub_arm = node.create_subscription::<Bool, _>("/drone/arm", move |msg: Bool| {
        let new_armed = msg.data;
        let prev = st.armed.swap(new_armed, Ordering::AcqRel);
        if new_armed && !prev {
            st.arm_reset_pending.store(true, Ordering::Release);
            println!("[pid_controller_rust] ARMED");
        } else if !new_armed && prev {
            st.hover_hold.store(false, Ordering::Relaxed);
            println!("[pid_controller_rust] DISARMED");
        }
    })?;

    let st = Arc::clone(&state);
    let _sub_hover =
        node.create_subscription::<Bool, _>("/drone/hover_hold", move |msg: Bool| {
            let new_hover = msg.data && st.armed.load(Ordering::Acquire);
            let prev = st.hover_hold.swap(new_hover, Ordering::AcqRel);
            if new_hover && !prev {
                st.hover_reset_pending.store(true, Ordering::Release);
                println!("[pid_controller_rust] HOVER HOLD ON");
            }
        })?;

    let st = Arc::clone(&state);
    let _sub_sp =
        node.create_subscription::<Twist, _>("/drone/setpoint", move |msg: Twist| {
            store_f64(&st.pilot_vx, msg.linear.x);
            store_f64(&st.pilot_vy, msg.linear.y);
            store_f64(&st.pilot_vz, msg.linear.z);
            store_f64(&st.pilot_roll_cmd, msg.angular.x);
            store_f64(&st.pilot_yaw, msg.angular.z);
        })?;

    let st = Arc::clone(&state);
    let _sub_gains = node.create_subscription::<Float64MultiArray, _>(
        "/drone/pid_gains",
        move |msg: Float64MultiArray| {
            let data = msg.data.as_slice();
            if data.len() >= 6 {
                st.gains_z.set(data[0], data[1], data[2]);
                st.gains_level.set(data[3], data[4], data[5]);
            }
        },
    )?;

    // Dedicated 50 Hz control loop thread (zero GC, lock-free atomics)
    let ctrl_state = Arc::clone(&state);
    let ctrl_handle = thread::Builder::new()
        .name("pid_control_50hz".into())
        .spawn(move || {
            let mut pid_z = DiscretePid::new(1.2);
            let mut pid_x = DiscretePid::new(0.8);
            let mut pid_y = DiscretePid::new(0.8);
            let mut pid_roll = DiscretePid::new(2.5);
            let mut pid_pitch = DiscretePid::new(2.5);

            let mut target_alt = 0.0_f64;
            let mut hold_x = 0.0_f64;
            let mut hold_y = 0.0_f64;

            let period = Duration::from_secs_f64(DT);
            let mut next_tick = Instant::now();

            while ctrl_state.running.load(Ordering::Acquire) {
                next_tick += period;

                let mut twist = Twist::default();
                if !ctrl_state.armed.load(Ordering::Acquire) {
                    let _ = pub_cmd.publish(&twist);
                    let zero = Float64 { data: 0.0 };
                    let _ = pub_fl.publish(&zero);
                    let _ = pub_fr.publish(&zero);
                    let _ = pub_bl.publish(&zero);
                    let _ = pub_br.publish(&zero);
                } else {
                    let roll = load_f64(&ctrl_state.roll);
                    let pitch = load_f64(&ctrl_state.pitch);
                    let yaw = load_f64(&ctrl_state.yaw);
                    let altitude = load_f64(&ctrl_state.altitude);
                    let pos_x = load_f64(&ctrl_state.pos_x);
                    let pos_y = load_f64(&ctrl_state.pos_y);

                    if ctrl_state.arm_reset_pending.swap(false, Ordering::AcqRel) {
                        pid_z.reset();
                        pid_x.reset();
                        pid_y.reset();
                        pid_roll.reset();
                        pid_pitch.reset();
                        target_alt = altitude.max(0.35);
                        hold_x = pos_x;
                        hold_y = pos_y;
                    }

                    if ctrl_state.hover_reset_pending.swap(false, Ordering::AcqRel) {
                        target_alt = altitude;
                        hold_x = pos_x;
                        hold_y = pos_y;
                        pid_x.reset();
                        pid_y.reset();
                    }

                    let pvx = load_f64(&ctrl_state.pilot_vx);
                    let pvy = load_f64(&ctrl_state.pilot_vy);
                    let pvz = load_f64(&ctrl_state.pilot_vz);
                    let pyaw = load_f64(&ctrl_state.pilot_yaw);
                    let proll = load_f64(&ctrl_state.pilot_roll_cmd);
                    let hover = ctrl_state.hover_hold.load(Ordering::Relaxed);

                    let (zkp, zki, zkd) = ctrl_state.gains_z.get();
                    let (lkp, lki, lkd) = ctrl_state.gains_level.get();

                    // 1. Altitude loop
                    let vz_cmd = if pvz.abs() > 0.01 {
                        target_alt = (target_alt + pvz * DT).clamp(0.0, 40.0);
                        pvz
                    } else {
                        pid_z.compute(zkp, zki, zkd, target_alt - altitude, DT)
                    };

                    // 2. Horizontal velocity + roll lateral drift vs hover hold
                    let roll_lateral_vy = -roll.sin() * 1.2;
                    let (vx_cmd, vy_cmd) = if pvx.abs() > 0.01 || pvy.abs() > 0.01 || proll.abs() > 0.01 {
                        hold_x = pos_x;
                        hold_y = pos_y;
                        (pvx, pvy + roll_lateral_vy)
                    } else if hover {
                        let ex = hold_x - pos_x;
                        let ey = hold_y - pos_y;
                        let cy = yaw.cos();
                        let sy = yaw.sin();
                        (
                            pid_x.compute(0.6, 0.05, 0.20, ex * cy + ey * sy, DT),
                            pid_y.compute(0.6, 0.05, 0.20, -ex * sy + ey * cy, DT),
                        )
                    } else {
                        (0.0, 0.0)
                    };

                    // 3. Attitude PID tracking (auto-level + direct roll command)
                    let target_roll = if proll.abs() > 0.001 {
                        proll
                    } else {
                        -pvy * 0.22
                    };
                    let target_pitch = vx_cmd * 0.22;
                    let wx_cmd = pid_roll.compute(lkp, lki, lkd, target_roll - roll, DT);
                    let wy_cmd = pid_pitch.compute(lkp, lki, lkd, target_pitch - pitch, DT);

                    twist.linear.x = vx_cmd;
                    twist.linear.y = vy_cmd;
                    twist.linear.z = vz_cmd;
                    twist.angular.x = wx_cmd;
                    twist.angular.y = wy_cmd;
                    twist.angular.z = pyaw;
                    let _ = pub_cmd.publish(&twist);

                    // 4. Differential rotor mixer
                    let base_rpm = 45.0 + vz_cmd * 15.0;
                    let _ = pub_fl.publish(&Float64 {
                        data: (base_rpm - wy_cmd * 3.0 + wx_cmd * 3.0).max(15.0),
                    });
                    let _ = pub_fr.publish(&Float64 {
                        data: (base_rpm - wy_cmd * 3.0 - wx_cmd * 3.0).max(15.0),
                    });
                    let _ = pub_bl.publish(&Float64 {
                        data: (base_rpm + wy_cmd * 3.0 + wx_cmd * 3.0).max(15.0),
                    });
                    let _ = pub_br.publish(&Float64 {
                        data: (base_rpm + wy_cmd * 3.0 - wx_cmd * 3.0).max(15.0),
                    });
                }

                let now = Instant::now();
                if next_tick > now {
                    thread::sleep(next_tick - now);
                } else {
                    next_tick = now;
                }
            }
        })
        .expect("Failed to spawn 50 Hz control thread");

    println!("[pid_controller_rust] Rust PID flight controller active at 50 Hz (rclrs 0.8).");
    let _errors = executor.spin(SpinOptions::default());

    state.running.store(false, Ordering::Release);
    let _ = ctrl_handle.join();
    Ok(())
}
