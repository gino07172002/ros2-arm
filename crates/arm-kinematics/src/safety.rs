//! Independent 120 Hz Safety Supervisor (virtual safety fence, soft joint limits,
//! velocity guard, singularity proximity warning, obstacle AABB clearance, and E-Stop latch).
//!
//! **Industry classification: IN-HOUSE CUSTOM CORE (Safety-Critical Layer)**
//! Even when using MoveIt 2 + ros2_control, industrial cells ALWAYS enforce an independent
//! real-time safety supervisor that monitors joint limits, workspace virtual fences,
//! manipulability, and hard E-Stop latches at deterministic control rate.

use crate::kinematics::{forward_kinematics, geometric_jacobian, manipulability, FkResult};
use crate::model::{FANUC_M10IA_JOINTS, NUM_JOINTS, TABLE_TOP_Z_ROS};
use glam::Vec3;
use serde::{Deserialize, Serialize};

/// Axis-aligned bounding box in ROS `base_link` (Z-up) coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb {
    pub const fn new(min: Vec3, max: Vec3) -> Self {
        Self { min, max }
    }

    pub fn center(self) -> Vec3 {
        (self.min + self.max) * 0.5
    }

    pub fn size(self) -> Vec3 {
        self.max - self.min
    }

    pub fn contains_point(self, p: Vec3) -> bool {
        p.x >= self.min.x
            && p.x <= self.max.x
            && p.y >= self.min.y
            && p.y <= self.max.y
            && p.z >= self.min.z
            && p.z <= self.max.z
    }

    /// Distance from point `p` to this box (`0.0` if inside).
    pub fn distance_to_point(self, p: Vec3) -> f32 {
        let clamped = p.clamp(self.min, self.max);
        (p - clamped).length()
    }

    /// Approximate segment-vs-expanded-AABB intersection (sampling along capsule centerline).
    pub fn intersects_capsule(self, a: Vec3, b: Vec3, radius: f32) -> bool {
        let expanded = Aabb::new(self.min - Vec3::splat(radius), self.max + Vec3::splat(radius));
        const SAMPLES: usize = 8;
        for i in 0..=SAMPLES {
            let t = i as f32 / SAMPLES as f32;
            if expanded.contains_point(a.lerp(b, t)) {
                return true;
            }
        }
        false
    }
}

/// Workspace virtual fence (permitted TCP volume in ROS Z-up frame).
pub const WORKSPACE_FENCE: Aabb = Aabb::new(
    Vec3::new(-0.55, -0.95, 0.22),
    Vec3::new(1.32, 0.95, 1.85),
);

/// Workcell table footprint (TCP must stay above `TABLE_TOP_Z_ROS + 0.015` when over table).
pub const TABLE_FOOTPRINT_MIN: [f32; 2] = [0.42, -0.68];
pub const TABLE_FOOTPRINT_MAX: [f32; 2] = [1.16, 0.68];

/// Toggleable center safety/obstacle wall (used to demonstrate MoveIt 2 collision avoidance).
pub const OBSTACLE_WALL_BOX: Aabb = Aabb::new(
    Vec3::new(0.56, -0.045, TABLE_TOP_Z_ROS),
    Vec3::new(1.06, 0.045, TABLE_TOP_Z_ROS + 0.40),
);

pub const SOFT_LIMIT_MARGIN_RAD: f32 = 0.14;
pub const MANIPULABILITY_WARN: f32 = 0.035;
pub const MANIPULABILITY_CRITICAL: f32 = 0.010;

/// Overall safety severity level.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SafetyLevel {
    Normal,
    Warning,
    Fault,
    Estop,
}

/// Per-tick diagnostics produced by the Safety Supervisor.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SafetyReport {
    pub level: SafetyLevel,
    pub estop_latched: bool,
    pub manipulability: f32,
    pub singularity_warning: bool,
    pub soft_limit_joints: [bool; NUM_JOINTS],
    pub fence_violation: bool,
    pub table_collision: bool,
    pub obstacle_collision: bool,
    pub velocity_violation: bool,
    pub min_obstacle_clearance_m: f32,
    pub reason: Option<String>,
}

/// Real-time safety monitor stateful latch.
#[derive(Clone, Debug)]
pub struct SafetySupervisor {
    pub estop_latched: bool,
    pub estop_reason: Option<String>,
    pub virtual_fence_enabled: bool,
    pub obstacle_enabled: bool,
}

impl Default for SafetySupervisor {
    fn default() -> Self {
        Self {
            estop_latched: false,
            estop_reason: None,
            virtual_fence_enabled: true,
            obstacle_enabled: true,
        }
    }
}

impl SafetySupervisor {
    pub fn trigger_estop(&mut self, reason: impl Into<String>) {
        self.estop_latched = true;
        self.estop_reason = Some(reason.into());
    }

    pub fn reset_estop(&mut self) {
        self.estop_latched = false;
        self.estop_reason = None;
    }

    /// Evaluate instantaneous safety of joint state `q`, velocity `dq`, and precomputed `fk`.
    pub fn evaluate(
        &self,
        q: [f32; NUM_JOINTS],
        dq: [f32; NUM_JOINTS],
        fk: &FkResult,
    ) -> SafetyReport {
        let jac = geometric_jacobian(fk);
        let manip = manipulability(&jac);
        let singularity_warning = manip < MANIPULABILITY_WARN;

        let mut soft_limit_joints = [false; NUM_JOINTS];
        let mut velocity_violation = false;
        for i in 0..NUM_JOINTS {
            let spec = FANUC_M10IA_JOINTS[i];
            if q[i] <= spec.lower + SOFT_LIMIT_MARGIN_RAD
                || q[i] >= spec.upper - SOFT_LIMIT_MARGIN_RAD
            {
                soft_limit_joints[i] = true;
            }
            if dq[i].abs() > spec.max_velocity * 1.10 {
                velocity_violation = true;
            }
        }

        let tcp_pos = fk.tcp_pose().position;
        let fence_violation =
            self.virtual_fence_enabled && !WORKSPACE_FENCE.contains_point(tcp_pos);

        let over_table = tcp_pos.x >= TABLE_FOOTPRINT_MIN[0]
            && tcp_pos.x <= TABLE_FOOTPRINT_MAX[0]
            && tcp_pos.y >= TABLE_FOOTPRINT_MIN[1]
            && tcp_pos.y <= TABLE_FOOTPRINT_MAX[1];
        let table_collision = over_table && tcp_pos.z < TABLE_TOP_Z_ROS - 0.005;

        let (obstacle_collision, min_clearance) = if self.obstacle_enabled {
            let hit = check_links_against_aabb(fk, OBSTACLE_WALL_BOX);
            let clearance = min_distance_to_aabb(fk, OBSTACLE_WALL_BOX);
            (hit, clearance)
        } else {
            (false, 9.99)
        };

        let (level, reason) = if self.estop_latched {
            (
                SafetyLevel::Estop,
                self.estop_reason
                    .clone()
                    .or_else(|| Some("Operator E-Stop active".into())),
            )
        } else if obstacle_collision {
            (
                SafetyLevel::Fault,
                Some("Collision with workcell obstacle barrier".into()),
            )
        } else if table_collision {
            (
                SafetyLevel::Fault,
                Some("TCP breached workbench surface safety plane".into()),
            )
        } else if fence_violation {
            (
                SafetyLevel::Fault,
                Some("TCP outside virtual safety fence".into()),
            )
        } else if velocity_violation {
            (
                SafetyLevel::Fault,
                Some("Joint velocity limit exceeded".into()),
            )
        } else if manip < MANIPULABILITY_CRITICAL {
            (
                SafetyLevel::Warning,
                Some(format!("Near kinematic singularity (w={manip:.4})")),
            )
        } else if singularity_warning {
            (
                SafetyLevel::Warning,
                Some(format!("Low manipulability margin (w={manip:.3})")),
            )
        } else if soft_limit_joints.iter().any(|&v| v) {
            (
                SafetyLevel::Warning,
                Some("Approaching joint soft limit".into()),
            )
        } else {
            (SafetyLevel::Normal, None)
        };

        SafetyReport {
            level,
            estop_latched: self.estop_latched,
            manipulability: manip,
            singularity_warning,
            soft_limit_joints,
            fence_violation,
            table_collision,
            obstacle_collision,
            velocity_violation,
            min_obstacle_clearance_m: min_clearance,
            reason,
        }
    }

    /// Check whether a candidate joint configuration collides with the active obstacle or table.
    pub fn pose_is_safe(&self, q: [f32; NUM_JOINTS]) -> bool {
        self.check_pose_reason(q).is_ok()
    }

    /// Return `Ok(())` if `q` clears the obstacle wall, table plane, and virtual fence,
    /// otherwise return a clear human-readable violation reason.
    pub fn check_pose_reason(&self, q: [f32; NUM_JOINTS]) -> Result<(), String> {
        let fk = forward_kinematics(q);
        let rep = self.evaluate(q, [0.0; NUM_JOINTS], &fk);
        if rep.obstacle_collision {
            return Err("安全監控攔截：觸碰中間障礙隔板".into());
        }
        if rep.table_collision {
            return Err("安全監控攔截：TCP 低於工作台安全平面".into());
        }
        if rep.fence_violation {
            return Err("安全監控攔截：TCP 超出工作空間虛擬安全圍籬".into());
        }
        Ok(())
    }

    /// Sample along a candidate trajectory and reject any path that breaches the obstacle wall,
    /// workbench safety plane, or virtual workspace fence.
    pub fn trajectory_is_safe(&self, traj: &crate::trajectory::Trajectory) -> Result<(), String> {
        let dur = traj.duration();
        let steps = ((dur / 0.04).ceil() as usize).clamp(12, 160);
        for i in 0..=steps {
            let t = dur * (i as f32 / steps as f32);
            if let Some((q, _, _)) = traj.sample(t) {
                self.check_pose_reason(q)?;
            }
        }
        Ok(())
    }
}

/// Check robot forearm/wrist/gripper link capsules against an obstacle AABB.
pub fn check_links_against_aabb(fk: &FkResult, box_aabb: Aabb) -> bool {
    let p2 = fk.links[2].col(3).truncate();
    let p3 = fk.links[3].col(3).truncate();
    let p4 = fk.links[4].col(3).truncate();
    let p5 = fk.links[5].col(3).truncate();
    let p_tool = fk.tool0.col(3).truncate();
    let p_tcp = fk.tcp.col(3).truncate();

    box_aabb.intersects_capsule(p2, p3, 0.08)
        || box_aabb.intersects_capsule(p3, p4, 0.07)
        || box_aabb.intersects_capsule(p4, p5, 0.065)
        || box_aabb.intersects_capsule(p5, p_tool, 0.055)
        || box_aabb.intersects_capsule(p_tool, p_tcp, 0.045)
}

fn min_distance_to_aabb(fk: &FkResult, box_aabb: Aabb) -> f32 {
    let pts = [
        fk.links[3].col(3).truncate(),
        fk.links[4].col(3).truncate(),
        fk.links[5].col(3).truncate(),
        fk.tool0.col(3).truncate(),
        fk.tcp.col(3).truncate(),
    ];
    pts.into_iter()
        .map(|p| (box_aabb.distance_to_point(p) - 0.045).max(0.0))
        .fold(f32::MAX, f32::min)
}
