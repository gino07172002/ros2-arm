//! FANUC M-10iA 6-DOF industrial robotic arm kinematic model (matched to
//! `moveit_resources_fanuc_description/urdf/fanuc.urdf` and `joint_limits.yaml`)
//! plus ROS 2 (Z-up) <-> Axiom Engine (Y-up) rigid coordinate conversions.

use glam::{EulerRot, Mat4, Quat, Vec3};
use serde::{Deserialize, Serialize};
use std::f32::consts::{FRAC_PI_2, PI};

pub const NUM_JOINTS: usize = 6;

/// Parallel-jaw gripper length from `tool0` flange to fingertip Tool Center Point (meters).
pub const TCP_OFFSET_Z: f32 = 0.16;

/// Elevation of robot `base_link` above the Axiom workcell floor (meters).
/// The robot sits on a 0.04 m heavy steel baseplate bolted to the shop floor.
pub const BASE_ELEVATION_M: f32 = 0.04;

/// Workcell table top height in ROS `base_link` Z-up frame (meters).
pub const TABLE_TOP_Z_ROS: f32 = 0.42;

/// Optional motorized inbound conveyor belt geometry in ROS `base_link` Z-up frame (meters).
pub const CONVEYOR_TOP_Z_ROS: f32 = TABLE_TOP_Z_ROS + 0.024;
pub const CONVEYOR_Y_CENTER: f32 = 0.34;
pub const CONVEYOR_Y_HALF_W: f32 = 0.11;
pub const CONVEYOR_X_MIN: f32 = 0.43;
pub const CONVEYOR_X_MAX: f32 = 1.15;
pub const CONVEYOR_TRACK_X_MIN: f32 = 0.54;
pub const CONVEYOR_TRACK_X_MAX: f32 = 1.03;

/// Static specification of a single revolute joint from URDF.
#[derive(Clone, Copy, Debug)]
pub struct JointSpec {
    pub name: &'static str,
    /// Origin offset from parent link frame in ROS Z-up coordinates (meters).
    pub origin: Vec3,
    /// Unit rotation axis in local joint frame (ROS Z-up).
    pub axis: Vec3,
    /// Hard lower joint limit (radians).
    pub lower: f32,
    /// Hard upper joint limit (radians).
    pub upper: f32,
    /// Maximum joint velocity (rad/s) from `joint_limits.yaml`.
    pub max_velocity: f32,
    /// Maximum joint acceleration (rad/s^2) from `joint_limits.yaml` (scaled for industrial cell).
    pub max_acceleration: f32,
}

/// Exact FANUC M-10iA kinematic chain matching `fanuc.urdf`.
#[allow(clippy::approx_constant)]
pub const FANUC_M10IA_JOINTS: [JointSpec; NUM_JOINTS] = [
    JointSpec {
        name: "joint_1",
        origin: Vec3::new(0.0, 0.0, 0.450),
        axis: Vec3::new(0.0, 0.0, 1.0),
        lower: -3.14,
        upper: 3.14,
        max_velocity: 3.67,
        max_acceleration: 2.20,
    },
    JointSpec {
        name: "joint_2",
        origin: Vec3::new(0.150, 0.0, 0.0),
        axis: Vec3::new(0.0, 1.0, 0.0),
        lower: -1.57,
        upper: 2.79,
        max_velocity: 3.32,
        max_acceleration: 2.00,
    },
    JointSpec {
        name: "joint_3",
        origin: Vec3::new(0.0, 0.0, 0.600),
        axis: Vec3::new(0.0, -1.0, 0.0),
        lower: -3.14,
        upper: 4.61,
        max_velocity: 3.67,
        max_acceleration: 2.20,
    },
    JointSpec {
        name: "joint_4",
        origin: Vec3::new(0.0, 0.0, 0.200),
        axis: Vec3::new(-1.0, 0.0, 0.0),
        lower: -3.31,
        upper: 3.31,
        max_velocity: 6.98,
        max_acceleration: 4.20,
    },
    JointSpec {
        name: "joint_5",
        origin: Vec3::new(0.640, 0.0, 0.0),
        axis: Vec3::new(0.0, -1.0, 0.0),
        lower: -3.31,
        upper: 3.31,
        max_velocity: 6.98,
        max_acceleration: 4.20,
    },
    JointSpec {
        name: "joint_6",
        origin: Vec3::new(0.100, 0.0, 0.0),
        axis: Vec3::new(-1.0, 0.0, 0.0),
        lower: -6.28,
        upper: 6.28,
        max_velocity: 10.47,
        max_acceleration: 6.00,
    },
];

/// Fixed rotation from `link_6` to `tool0` (`rpy="3.1415926535 -1.570796327 0"`).
/// Maps `tool0` +Z outward along `link_6` +X.
pub fn link6_to_tool0_quat() -> Quat {
    Quat::from_euler(EulerRot::ZYX, 0.0, -FRAC_PI_2, PI)
}

/// Top-down grasp orientation in ROS `base_link` frame:
/// TCP +Z points straight down `(0, 0, -1)`, yaw rotates gripper fingers around world Z.
pub fn top_down_orientation(yaw_rad: f32) -> Quat {
    Quat::from_rotation_z(yaw_rad) * Quat::from_rotation_x(PI)
}

/// Named industrial arm poses (radians).
pub const POSE_ZERO: [f32; NUM_JOINTS] = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
/// Poised ready pose facing straight down (`P = 0.0°`) over the workcell table, clear above the obstacle wall.
pub const POSE_READY: [f32; NUM_JOINTS] = [0.0, 0.05, 0.15, 0.0, -1.6708, 0.0];
/// Compact parked home pose.
pub const POSE_HOME: [f32; NUM_JOINTS] = [0.0, -0.20, 0.25, 0.0, -1.15, 0.0];

/// Proper rotation converting ROS 2 Z-up right-handed frame into Axiom Y-up right-handed frame:
/// `x_ax = x_ros`, `y_ax = z_ros`, `z_ax = -y_ros`.
pub fn ros_to_axiom_quat() -> Quat {
    Quat::from_rotation_x(-FRAC_PI_2)
}

/// Homogeneous transform placing robot `base_link` (ROS Z-up) into Axiom world space (Y-up).
pub fn ros_to_axiom_mat() -> Mat4 {
    Mat4::from_translation(Vec3::new(0.0, BASE_ELEVATION_M, 0.0))
        * Mat4::from_quat(ros_to_axiom_quat())
}

/// Inverse transform from Axiom world space (Y-up) into robot `base_link` (ROS Z-up).
pub fn axiom_to_ros_mat() -> Mat4 {
    ros_to_axiom_mat().inverse()
}

/// Convert a 3D point from ROS `base_link` frame to Axiom world space.
pub fn ros_point_to_axiom(p: Vec3) -> Vec3 {
    ros_to_axiom_mat().transform_point3(p)
}

/// Convert a 3D point from Axiom world space to ROS `base_link` frame.
pub fn axiom_point_to_ros(p: Vec3) -> Vec3 {
    axiom_to_ros_mat().transform_point3(p)
}

/// Convert a 3D ray `(origin, direction)` from Axiom world space to ROS `base_link` frame.
pub fn axiom_ray_to_ros(origin: Vec3, dir: Vec3) -> (Vec3, Vec3) {
    let inv = axiom_to_ros_mat();
    (
        inv.transform_point3(origin),
        inv.transform_vector3(dir).normalize_or_zero(),
    )
}

/// Clamp every joint angle to its URDF hard limits.
pub fn clamp_joints(mut q: [f32; NUM_JOINTS]) -> [f32; NUM_JOINTS] {
    for i in 0..NUM_JOINTS {
        q[i] = q[i].clamp(FANUC_M10IA_JOINTS[i].lower, FANUC_M10IA_JOINTS[i].upper);
    }
    q
}

/// Cartesian pose in ROS `base_link` Z-up coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    pub position: Vec3,
    pub rotation: Quat,
}

impl Pose {
    pub fn new(position: Vec3, rotation: Quat) -> Self {
        Self {
            position,
            rotation: rotation.normalize(),
        }
    }

    pub fn matrix(self) -> Mat4 {
        Mat4::from_rotation_translation(self.rotation, self.position)
    }

    /// Extrinsic XYZ (URDF roll-pitch-yaw) in radians.
    pub fn rpy(self) -> [f32; 3] {
        let (yaw, pitch, roll) = self.rotation.to_euler(EulerRot::ZYX);
        [roll, pitch, yaw]
    }

    pub fn from_pos_rpy(position: Vec3, rpy: [f32; 3]) -> Self {
        Self::new(position, Quat::from_euler(EulerRot::ZYX, rpy[2], rpy[1], rpy[0]))
    }
}
