//! C^2 quintic polynomial time-scaling, PTP / LIN trajectory generators, and
//! multi-waypoint trajectory playback (compatible with ROS 2 `trajectory_msgs/JointTrajectory`).

use crate::kinematics::{forward_kinematics, solve_ik_dls, IkConfig};
use crate::model::{Pose, FANUC_M10IA_JOINTS, NUM_JOINTS};
use glam::Vec3;
use serde::{Deserialize, Serialize};

/// Motion interpolation profile (matches industrial ABB/FANUC/Pilz terminology).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "UPPERCASE")]
pub enum MotionType {
    /// Point-to-Point joint-space motion (fastest, curves in Cartesian space).
    Ptp,
    /// Cartesian Linear motion (straight TCP path with SLERP orientation).
    Lin,
}

/// One timed joint-space waypoint (1:1 compatible with `trajectory_msgs/JointTrajectoryPoint`).
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct TrajectoryPoint {
    pub time_sec: f32,
    pub positions: [f32; NUM_JOINTS],
}

/// Compiled trajectory ready for deterministic 120 Hz sampling and 3D TCP preview.
#[derive(Clone, Debug, Default)]
pub struct Trajectory {
    pub points: Vec<TrajectoryPoint>,
    pub tcp_preview: Vec<Vec3>,
    pub label: String,
}

impl Trajectory {
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    pub fn duration(&self) -> f32 {
        self.points.last().map_or(0.0, |p| p.time_sec)
    }

    /// Build a trajectory from external waypoints (e.g. planned by MoveIt 2 in WSL2).
    pub fn from_waypoints(label: impl Into<String>, points: Vec<TrajectoryPoint>) -> Self {
        let tcp_preview = points
            .iter()
            .map(|p| forward_kinematics(p.positions).tcp_pose().position)
            .collect();
        Self {
            points,
            tcp_preview,
            label: label.into(),
        }
    }

    /// Sample joint positions and approximate velocities at time `t` seconds.
    pub fn sample(&self, t: f32) -> Option<([f32; NUM_JOINTS], [f32; NUM_JOINTS], bool)> {
        if self.points.is_empty() {
            return None;
        }
        if self.points.len() == 1 || t <= 0.0 {
            return Some((self.points[0].positions, [0.0; NUM_JOINTS], self.points.len() == 1));
        }
        let total = self.duration();
        if t >= total {
            return Some((self.points.last()?.positions, [0.0; NUM_JOINTS], true));
        }

        // Binary search the active segment.
        let idx = self
            .points
            .partition_point(|p| p.time_sec <= t)
            .saturating_sub(1)
            .min(self.points.len() - 2);
        let a = self.points[idx];
        let b = self.points[idx + 1];
        let dt = (b.time_sec - a.time_sec).max(1e-5);
        let u = ((t - a.time_sec) / dt).clamp(0.0, 1.0);

        let mut q = [0.0_f32; NUM_JOINTS];
        let mut dq = [0.0_f32; NUM_JOINTS];
        for i in 0..NUM_JOINTS {
            let delta = b.positions[i] - a.positions[i];
            q[i] = a.positions[i] + delta * u;
            dq[i] = delta / dt;
        }
        Some((q, dq, false))
    }
}

/// Quintic minimum-jerk scalar time scaling `s(u) = 10u^3 - 15u^4 + 6u^5` on `u in [0, 1]`.
/// Guarantees `s(0)=0, s(1)=1, s'(0)=s'(1)=0, s''(0)=s''(1)=0` with peak velocity `1.875 / T`
/// and peak acceleration `5.7735 / T^2`.
pub fn quintic_scale(u: f32) -> f32 {
    let u = u.clamp(0.0, 1.0);
    let u3 = u * u * u;
    u3 * (10.0 + u * (-15.0 + 6.0 * u))
}

/// First derivative `ds/du = 30 u^2 (1 - u)^2`.
pub fn quintic_velocity_scale(u: f32) -> f32 {
    let u = u.clamp(0.0, 1.0);
    let om = 1.0 - u;
    30.0 * u * u * om * om
}

/// Plan a smooth joint-space PTP trajectory respecting every joint's velocity and acceleration
/// limits scaled by `speed_scale` (`0.1..=1.0`).
pub fn plan_ptp(
    start: [f32; NUM_JOINTS],
    goal: [f32; NUM_JOINTS],
    speed_scale: f32,
    label: impl Into<String>,
) -> Trajectory {
    let speed = speed_scale.clamp(0.1, 1.0);
    let mut duration = 0.25_f32;
    for i in 0..NUM_JOINTS {
        let dist = (goal[i] - start[i]).abs();
        let vmax = FANUC_M10IA_JOINTS[i].max_velocity * speed * 0.75;
        let amax = FANUC_M10IA_JOINTS[i].max_acceleration * speed * 0.75;
        let t_vel = 1.875 * dist / vmax.max(0.05);
        let t_acc = (5.7735 * dist / amax.max(0.05)).sqrt();
        duration = duration.max(t_vel).max(t_acc);
    }

    let steps = ((duration * 40.0).ceil() as usize).clamp(12, 240);
    let mut points = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let u = k as f32 / steps as f32;
        let s = quintic_scale(u);
        let mut q = [0.0_f32; NUM_JOINTS];
        for i in 0..NUM_JOINTS {
            q[i] = start[i] + (goal[i] - start[i]) * s;
        }
        points.push(TrajectoryPoint {
            time_sec: duration * u,
            positions: q,
        });
    }
    Trajectory::from_waypoints(label, points)
}

/// Plan a Cartesian Linear (LIN) trajectory by straight-line TCP interpolation + SLERP
/// orientation, solved continuously via DLS IK. Returns `Err` if any segment fails IK.
pub fn plan_lin(
    start_joints: [f32; NUM_JOINTS],
    goal_pose: Pose,
    speed_scale: f32,
    label: impl Into<String>,
) -> Result<Trajectory, String> {
    let speed = speed_scale.clamp(0.1, 1.0);
    let start_pose = forward_kinematics(start_joints).tcp_pose();
    let lin_dist = (goal_pose.position - start_pose.position).length();
    let rot_dist = start_pose.rotation.angle_between(goal_pose.rotation);

    // Industrial linear TCP limits matching `pilz_cartesian_limits.yaml` (scaled gently).
    let max_lin_vel = 0.65 * speed;
    let max_rot_vel = 1.20 * speed;
    let duration = (1.875 * lin_dist / max_lin_vel)
        .max(1.875 * rot_dist / max_rot_vel)
        .max(0.30);

    let steps = ((lin_dist / 0.015).ceil() as usize).clamp(16, 160);
    let ik_cfg = IkConfig {
        max_iterations: 48,
        pos_tolerance_m: 0.0008,
        rot_tolerance_rad: 0.004,
        ..IkConfig::default()
    };

    let mut points = Vec::with_capacity(steps + 1);
    let mut seed = start_joints;
    points.push(TrajectoryPoint {
        time_sec: 0.0,
        positions: start_joints,
    });

    for k in 1..=steps {
        let u = k as f32 / steps as f32;
        let s = quintic_scale(u);
        let pos = start_pose.position.lerp(goal_pose.position, s);
        let rot = start_pose.rotation.slerp(goal_pose.rotation, s);
        let res = solve_ik_dls(seed, Pose::new(pos, rot), ik_cfg);
        if !res.converged {
            return Err(format!(
                "LIN IK failed at step {k}/{steps} (pos_err={:.1}mm)",
                res.pos_error_m * 1000.0
            ));
        }
        // Guard against sudden joint flips (e.g., wrist singularity branch jump).
        let max_jump = (0..NUM_JOINTS)
            .map(|i| (res.joints[i] - seed[i]).abs())
            .fold(0.0_f32, f32::max);
        if max_jump > 0.65 {
            return Err(format!(
                "LIN continuity fault at step {k}/{steps} (joint jump {:.2} rad near singularity)",
                max_jump
            ));
        }
        seed = res.joints;
        points.push(TrajectoryPoint {
            time_sec: duration * u,
            positions: res.joints,
        });
    }
    Ok(Trajectory::from_waypoints(label, points))
}

/// Concatenate multiple sub-trajectories (e.g., an obstacle-clearing arched transit) cleanly.
pub fn concat_trajectories(label: impl Into<String>, parts: &[Trajectory]) -> Trajectory {
    let mut points = Vec::new();
    let mut t_offset = 0.0_f32;
    for part in parts {
        if part.points.is_empty() {
            continue;
        }
        let skip = usize::from(!points.is_empty());
        for pt in part.points.iter().skip(skip) {
            points.push(TrajectoryPoint {
                time_sec: t_offset + pt.time_sec,
                positions: pt.positions,
            });
        }
        t_offset += part.duration();
    }
    Trajectory::from_waypoints(label, points)
}
