//! ABI-exact ROS 2 Lyrical Luth C typesupport bindings for the 7 quadcopter topics.
//! Compatible with `rclrs 0.8.0` and `rosidl_runtime_rs 0.7.0` (including Lyrical BufferFlags).

use std::borrow::Cow;
use std::ffi::c_void;

use rosidl_runtime_rs::{Message, RmwMessage, Sequence, SequenceAlloc, SequenceLayout, String as RosString};

macro_rules! impl_msg_self {
    ($t:ty, $type_name:expr, $ts_lib:literal, $ts_fn:ident, $gen_lib:literal, $init_fn:ident, $seq_init:ident, $seq_fini:ident, $seq_copy:ident) => {
        #[link(name = $ts_lib)]
        extern "C" {
            fn $ts_fn() -> *const c_void;
        }
        #[link(name = $gen_lib)]
        extern "C" {
            fn $init_fn(msg: *mut $t) -> bool;
            fn $seq_init(seq: *mut Sequence<$t>, size: usize) -> bool;
            fn $seq_fini(seq: *mut Sequence<$t>);
            fn $seq_copy(in_seq: &Sequence<$t>, out_seq: *mut Sequence<$t>) -> bool;
        }

        impl Default for $t {
            fn default() -> Self {
                unsafe {
                    let mut msg = std::mem::zeroed();
                    if !$init_fn(&mut msg) {
                        panic!("{} failed", stringify!($init_fn));
                    }
                    msg
                }
            }
        }

        impl SequenceAlloc for $t {
            fn sequence_init(seq: &mut Sequence<Self>, size: usize) -> bool {
                unsafe { $seq_init(seq, size) }
            }
            fn sequence_fini(seq: &mut Sequence<Self>) {
                unsafe { $seq_fini(seq) }
            }
            fn sequence_copy(in_seq: &Sequence<Self>, out_seq: &mut Sequence<Self>) -> bool {
                unsafe { $seq_copy(in_seq, out_seq) }
            }
        }

        impl Message for $t {
            type RmwMsg = Self;
            fn into_rmw_message(msg_cow: Cow<'_, Self>) -> Cow<'_, Self::RmwMsg> {
                msg_cow
            }
            fn from_rmw_message(msg: Self::RmwMsg) -> Self {
                msg
            }
        }

        impl RmwMessage for $t {
            const TYPE_NAME: &'static str = $type_name;
            fn get_type_support() -> *const c_void {
                unsafe { $ts_fn() }
            }
        }
    };
}

// ---------- builtin_interfaces ----------
#[repr(C)]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Time {
    pub sec: i32,
    pub nanosec: u32,
}

// ---------- std_msgs ----------
#[repr(C)]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Header {
    pub stamp: Time,
    pub frame_id: RosString,
}

#[repr(C)]
#[derive(Clone, Debug, PartialEq)]
pub struct Bool {
    pub data: bool,
}
impl_msg_self!(
    Bool,
    "std_msgs/msg/Bool",
    "std_msgs__rosidl_typesupport_c",
    rosidl_typesupport_c__get_message_type_support_handle__std_msgs__msg__Bool,
    "std_msgs__rosidl_generator_c",
    std_msgs__msg__Bool__init,
    std_msgs__msg__Bool__Sequence__init,
    std_msgs__msg__Bool__Sequence__fini,
    std_msgs__msg__Bool__Sequence__copy
);

#[repr(C)]
#[derive(Clone, Debug, PartialEq)]
pub struct Float64 {
    pub data: f64,
}
impl_msg_self!(
    Float64,
    "std_msgs/msg/Float64",
    "std_msgs__rosidl_typesupport_c",
    rosidl_typesupport_c__get_message_type_support_handle__std_msgs__msg__Float64,
    "std_msgs__rosidl_generator_c",
    std_msgs__msg__Float64__init,
    std_msgs__msg__Float64__Sequence__init,
    std_msgs__msg__Float64__Sequence__fini,
    std_msgs__msg__Float64__Sequence__copy
);

#[repr(C)]
#[derive(Clone, Debug, PartialEq)]
pub struct MultiArrayDimension {
    pub label: RosString,
    pub size: u32,
    pub stride: u32,
}

#[link(name = "std_msgs__rosidl_generator_c")]
extern "C" {
    fn std_msgs__msg__MultiArrayDimension__init(msg: *mut MultiArrayDimension) -> bool;
    fn std_msgs__msg__MultiArrayDimension__Sequence__init(
        seq: *mut Sequence<MultiArrayDimension>,
        size: usize,
    ) -> bool;
    fn std_msgs__msg__MultiArrayDimension__Sequence__fini(seq: *mut Sequence<MultiArrayDimension>);
    fn std_msgs__msg__MultiArrayDimension__Sequence__copy(
        in_seq: &Sequence<MultiArrayDimension>,
        out_seq: *mut Sequence<MultiArrayDimension>,
    ) -> bool;
}

impl Default for MultiArrayDimension {
    fn default() -> Self {
        unsafe {
            let mut msg = std::mem::zeroed();
            assert!(std_msgs__msg__MultiArrayDimension__init(&mut msg));
            msg
        }
    }
}

impl SequenceLayout for MultiArrayDimension {
    type LayoutTail = ();
}

impl SequenceAlloc for MultiArrayDimension {
    fn sequence_init(seq: &mut Sequence<Self>, size: usize) -> bool {
        unsafe { std_msgs__msg__MultiArrayDimension__Sequence__init(seq, size) }
    }
    fn sequence_fini(seq: &mut Sequence<Self>) {
        unsafe { std_msgs__msg__MultiArrayDimension__Sequence__fini(seq) }
    }
    fn sequence_copy(in_seq: &Sequence<Self>, out_seq: &mut Sequence<Self>) -> bool {
        unsafe { std_msgs__msg__MultiArrayDimension__Sequence__copy(in_seq, out_seq) }
    }
}

#[repr(C)]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MultiArrayLayout {
    pub dim: Sequence<MultiArrayDimension>,
    pub data_offset: u32,
}

#[repr(C)]
#[derive(Clone, Debug, PartialEq)]
pub struct Float64MultiArray {
    pub layout: MultiArrayLayout,
    pub data: Sequence<f64>,
}
impl_msg_self!(
    Float64MultiArray,
    "std_msgs/msg/Float64MultiArray",
    "std_msgs__rosidl_typesupport_c",
    rosidl_typesupport_c__get_message_type_support_handle__std_msgs__msg__Float64MultiArray,
    "std_msgs__rosidl_generator_c",
    std_msgs__msg__Float64MultiArray__init,
    std_msgs__msg__Float64MultiArray__Sequence__init,
    std_msgs__msg__Float64MultiArray__Sequence__fini,
    std_msgs__msg__Float64MultiArray__Sequence__copy
);

// ---------- geometry_msgs ----------
#[repr(C)]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Point {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[repr(C)]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Quaternion {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub w: f64,
}

#[repr(C)]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Vector3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[repr(C)]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Pose {
    pub position: Point,
    pub orientation: Quaternion,
}

#[repr(C)]
#[derive(Clone, Debug, PartialEq)]
pub struct PoseWithCovariance {
    pub pose: Pose,
    pub covariance: [f64; 36],
}
impl Default for PoseWithCovariance {
    fn default() -> Self {
        Self {
            pose: Pose::default(),
            covariance: [0.0; 36],
        }
    }
}

#[repr(C)]
#[derive(Clone, Debug, PartialEq)]
pub struct Twist {
    pub linear: Vector3,
    pub angular: Vector3,
}
impl_msg_self!(
    Twist,
    "geometry_msgs/msg/Twist",
    "geometry_msgs__rosidl_typesupport_c",
    rosidl_typesupport_c__get_message_type_support_handle__geometry_msgs__msg__Twist,
    "geometry_msgs__rosidl_generator_c",
    geometry_msgs__msg__Twist__init,
    geometry_msgs__msg__Twist__Sequence__init,
    geometry_msgs__msg__Twist__Sequence__fini,
    geometry_msgs__msg__Twist__Sequence__copy
);

#[repr(C)]
#[derive(Clone, Debug, PartialEq)]
pub struct TwistWithCovariance {
    pub twist: Twist,
    pub covariance: [f64; 36],
}
impl Default for TwistWithCovariance {
    fn default() -> Self {
        Self {
            twist: Twist::default(),
            covariance: [0.0; 36],
        }
    }
}

// ---------- sensor_msgs ----------
#[repr(C)]
#[derive(Clone, Debug, PartialEq)]
pub struct Imu {
    pub header: Header,
    pub orientation: Quaternion,
    pub orientation_covariance: [f64; 9],
    pub angular_velocity: Vector3,
    pub angular_velocity_covariance: [f64; 9],
    pub linear_acceleration: Vector3,
    pub linear_acceleration_covariance: [f64; 9],
}
impl_msg_self!(
    Imu,
    "sensor_msgs/msg/Imu",
    "sensor_msgs__rosidl_typesupport_c",
    rosidl_typesupport_c__get_message_type_support_handle__sensor_msgs__msg__Imu,
    "sensor_msgs__rosidl_generator_c",
    sensor_msgs__msg__Imu__init,
    sensor_msgs__msg__Imu__Sequence__init,
    sensor_msgs__msg__Imu__Sequence__fini,
    sensor_msgs__msg__Imu__Sequence__copy
);

#[repr(C)]
#[derive(Clone, Debug, PartialEq)]
pub struct LaserScan {
    pub header: Header,
    pub angle_min: f32,
    pub angle_max: f32,
    pub angle_increment: f32,
    pub time_increment: f32,
    pub scan_time: f32,
    pub range_min: f32,
    pub range_max: f32,
    pub ranges: Sequence<f32>,
    pub intensities: Sequence<f32>,
}
impl_msg_self!(
    LaserScan,
    "sensor_msgs/msg/LaserScan",
    "sensor_msgs__rosidl_typesupport_c",
    rosidl_typesupport_c__get_message_type_support_handle__sensor_msgs__msg__LaserScan,
    "sensor_msgs__rosidl_generator_c",
    sensor_msgs__msg__LaserScan__init,
    sensor_msgs__msg__LaserScan__Sequence__init,
    sensor_msgs__msg__LaserScan__Sequence__fini,
    sensor_msgs__msg__LaserScan__Sequence__copy
);

// ---------- nav_msgs ----------
#[repr(C)]
#[derive(Clone, Debug, PartialEq)]
pub struct Odometry {
    pub header: Header,
    pub child_frame_id: RosString,
    pub pose: PoseWithCovariance,
    pub twist: TwistWithCovariance,
}
impl_msg_self!(
    Odometry,
    "nav_msgs/msg/Odometry",
    "nav_msgs__rosidl_typesupport_c",
    rosidl_typesupport_c__get_message_type_support_handle__nav_msgs__msg__Odometry,
    "nav_msgs__rosidl_generator_c",
    nav_msgs__msg__Odometry__init,
    nav_msgs__msg__Odometry__Sequence__init,
    nav_msgs__msg__Odometry__Sequence__fini,
    nav_msgs__msg__Odometry__Sequence__copy
);
