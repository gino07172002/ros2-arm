#![allow(clippy::needless_range_loop)]
//! Forward kinematics, exact geometric Jacobian, Yoshikawa manipulability index,
//! and Damped Least Squares (Levenberg-Marquardt) inverse kinematics.
//!
//! **Industry classification: IN-HOUSE CUSTOM CORE**
//! While MoveIt 2 handles offline / collision-aware global motion planning (OMPL, Pilz),
//! industrial controllers implement a deterministic high-rate (>=120 Hz) kinematics core
//! for live teach-pendant jogging, visual servoing, singularity guarding, and standalone
//! local control.

use crate::model::{
    clamp_joints, link6_to_tool0_quat, Pose, FANUC_M10IA_JOINTS, NUM_JOINTS, POSE_HOME, POSE_READY,
    TCP_OFFSET_Z,
};
use glam::{Mat4, Quat, Vec3};
use serde::{Deserialize, Serialize};

/// Complete forward-kinematics snapshot in ROS `base_link` (Z-up) coordinates.
#[derive(Clone, Debug)]
pub struct FkResult {
    /// World transform of `base_link` (identity) followed by `link_1`..`link_6`.
    pub links: [Mat4; NUM_JOINTS + 1],
    /// Transform of `tool0` flange frame.
    pub tool0: Mat4,
    /// Transform of Tool Center Point (gripper fingertips, `TCP_OFFSET_Z` past `tool0`).
    pub tcp: Mat4,
    /// Joint origin positions in `base_link` frame (used for Jacobian).
    pub joint_positions: [Vec3; NUM_JOINTS],
    /// Unit joint rotation axes in `base_link` frame (used for Jacobian).
    pub joint_axes: [Vec3; NUM_JOINTS],
}

impl FkResult {
    pub fn tcp_pose(&self) -> Pose {
        let (_, rotation, position) = self.tcp.to_scale_rotation_translation();
        Pose::new(position, rotation)
    }

    pub fn tool0_pose(&self) -> Pose {
        let (_, rotation, position) = self.tool0.to_scale_rotation_translation();
        Pose::new(position, rotation)
    }
}

/// Evaluate exact forward kinematics matching `fanuc.urdf` + parallel-jaw TCP offset.
pub fn forward_kinematics(q: [f32; NUM_JOINTS]) -> FkResult {
    let mut links = [Mat4::IDENTITY; NUM_JOINTS + 1];
    let mut joint_positions = [Vec3::ZERO; NUM_JOINTS];
    let mut joint_axes = [Vec3::Z; NUM_JOINTS];

    let mut current = Mat4::IDENTITY;
    for i in 0..NUM_JOINTS {
        let spec = FANUC_M10IA_JOINTS[i];
        let translated = current * Mat4::from_translation(spec.origin);
        let (_, rot, pos) = translated.to_scale_rotation_translation();
        joint_positions[i] = pos;
        joint_axes[i] = (rot * spec.axis).normalize();

        let joint_rot = Quat::from_axis_angle(spec.axis, q[i]);
        current = translated * Mat4::from_quat(joint_rot);
        links[i + 1] = current;
    }

    let tool0 = current * Mat4::from_quat(link6_to_tool0_quat());
    let tcp = tool0 * Mat4::from_translation(Vec3::new(0.0, 0.0, TCP_OFFSET_Z));

    FkResult {
        links,
        tool0,
        tcp,
        joint_positions,
        joint_axes,
    }
}

/// Analytical 6x6 geometric Jacobian `J[row][col]` mapping joint velocities `dq`
/// to spatial TCP twist `[vx, vy, vz, wx, wy, wz]^T` in `base_link` frame.
pub fn geometric_jacobian(fk: &FkResult) -> [[f32; NUM_JOINTS]; 6] {
    let p_tcp = fk.tcp.col(3).truncate();
    let mut j = [[0.0_f32; NUM_JOINTS]; 6];
    for col in 0..NUM_JOINTS {
        let z = fk.joint_axes[col];
        let v = z.cross(p_tcp - fk.joint_positions[col]);
        j[0][col] = v.x;
        j[1][col] = v.y;
        j[2][col] = v.z;
        j[3][col] = z.x;
        j[4][col] = z.y;
        j[5][col] = z.z;
    }
    j
}

/// Exact Yoshikawa manipulability index `w(q) = sqrt(det(J * J^T)) = |det(J)|`
/// for a 6-DOF manipulator. Approaches `0.0` at kinematic singularities
/// (wrist flip `joint_5 == 0`, elbow full extension, overhead shoulder singularity).
pub fn manipulability(j: &[[f32; 6]; 6]) -> f32 {
    det_6x6(*j).abs()
}

/// Configuration for the Damped Least Squares IK solver.
#[derive(Clone, Copy, Debug)]
pub struct IkConfig {
    pub max_iterations: usize,
    pub pos_tolerance_m: f32,
    pub rot_tolerance_rad: f32,
    /// Base Levenberg-Marquardt damping factor (increases automatically near singularities).
    pub base_damping: f32,
    /// Weight applied to orientation error relative to position error (1.0 = full 6D pose, 0.0 = position only).
    pub rot_weight: f32,
    /// Maximum joint step per iteration (radians) to prevent violent jumps.
    pub max_step_rad: f32,
}

impl Default for IkConfig {
    fn default() -> Self {
        Self {
            max_iterations: 96,
            pos_tolerance_m: 0.0005,
            rot_tolerance_rad: 0.002,
            base_damping: 0.04,
            rot_weight: 0.65,
            max_step_rad: 0.25,
        }
    }
}

/// Result of an inverse kinematics solve.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct IkResult {
    pub joints: [f32; NUM_JOINTS],
    pub converged: bool,
    pub pos_error_m: f32,
    pub rot_error_rad: f32,
    pub iterations: usize,
    pub manipulability: f32,
}

/// Compute shortest-arc orientation error vector `e_w` in `base_link` frame such that
/// integrating `e_w` rotates `current` toward `target`.
pub fn orientation_error(current: Quat, target: Quat) -> Vec3 {
    let mut q_err = target.normalize() * current.normalize().conjugate();
    if q_err.w < 0.0 {
        q_err = -q_err;
    }
    let v = Vec3::new(q_err.x, q_err.y, q_err.z);
    let v_len = v.length();
    if v_len < 1e-7 {
        2.0 * v
    } else {
        let angle = 2.0 * v_len.atan2(q_err.w);
        (v / v_len) * angle
    }
}

/// Solve 6-DOF inverse kinematics using adaptive Damped Least Squares (Levenberg-Marquardt)
/// with joint-limit enforcement and singularity-aware damping.
pub fn solve_ik_dls(q_seed: [f32; NUM_JOINTS], target: Pose, cfg: IkConfig) -> IkResult {
    let mut q = clamp_joints(q_seed);
    let mut iterations = 0;

    for iter in 0..cfg.max_iterations {
        iterations = iter + 1;
        let fk = forward_kinematics(q);
        let cur = fk.tcp_pose();
        let e_p = target.position - cur.position;
        let e_w = orientation_error(cur.rotation, target.rotation);

        let pos_err_len = e_p.length();
        let rot_err_len = e_w.length();

        let jac = geometric_jacobian(&fk);
        let manip = manipulability(&jac);

        let rot_ok = cfg.rot_weight <= 1e-4 || rot_err_len <= cfg.rot_tolerance_rad;
        if pos_err_len <= cfg.pos_tolerance_m && rot_ok {
            return IkResult {
                joints: q,
                converged: true,
                pos_error_m: pos_err_len,
                rot_error_rad: rot_err_len,
                iterations,
                manipulability: manip,
            };
        }

        // Build weighted 6D task error vector.
        let mut err = [
            e_p.x,
            e_p.y,
            e_p.z,
            e_w.x * cfg.rot_weight,
            e_w.y * cfg.rot_weight,
            e_w.z * cfg.rot_weight,
        ];

        // Scale Jacobian orientation rows by the same rot_weight.
        let mut jw = jac;
        for row in 3..6 {
            for col in 0..6 {
                jw[row][col] *= cfg.rot_weight;
            }
        }

        // Adaptive Levenberg-Marquardt damping: rises smoothly when approaching singularity.
        let sing_boost = if manip < 0.04 {
            let ratio = 1.0 - (manip / 0.04).clamp(0.0, 1.0);
            0.22 * ratio * ratio
        } else {
            0.0
        };
        let lambda = cfg.base_damping + sing_boost + 0.05 * pos_err_len.min(0.5);
        let lambda_sq = lambda * lambda;

        // Form A = Jw * Jw^T + lambda^2 * I (6x6 SPD matrix).
        let mut a = [[0.0_f32; 6]; 6];
        for r in 0..6 {
            for c in 0..6 {
                let mut sum = 0.0;
                for k in 0..6 {
                    sum += jw[r][k] * jw[c][k];
                }
                if r == c {
                    sum += lambda_sq;
                }
                a[r][c] = sum;
            }
        }

        // Solve A * y = err, then dq = Jw^T * y.
        let Some(y) = solve_6x6(a, &mut err) else {
            break;
        };

        let mut dq = [0.0_f32; NUM_JOINTS];
        let mut max_abs = 0.0_f32;
        for col in 0..NUM_JOINTS {
            let mut sum = 0.0;
            for r in 0..6 {
                sum += jw[r][col] * y[r];
            }
            dq[col] = sum;
            max_abs = max_abs.max(sum.abs());
        }

        // Clamp step norm to prevent violent configuration jumps.
        let scale = if max_abs > cfg.max_step_rad {
            cfg.max_step_rad / max_abs
        } else {
            1.0
        };

        for i in 0..NUM_JOINTS {
            q[i] = (q[i] + dq[i] * scale)
                .clamp(FANUC_M10IA_JOINTS[i].lower, FANUC_M10IA_JOINTS[i].upper);
        }
    }

    let fk = forward_kinematics(q);
    let cur = fk.tcp_pose();
    let pos_err_len = (target.position - cur.position).length();
    let rot_err_len = orientation_error(cur.rotation, target.rotation).length();
    let manip = manipulability(&geometric_jacobian(&fk));

    let rot_ok = cfg.rot_weight <= 1e-4 || rot_err_len <= cfg.rot_tolerance_rad * 2.0;
    IkResult {
        joints: q,
        converged: pos_err_len <= cfg.pos_tolerance_m * 2.0 && rot_ok,
        pos_error_m: pos_err_len,
        rot_error_rad: rot_err_len,
        iterations,
        manipulability: manip,
    }
}

/// Multi-seed DLS IK: tries the current joint configuration first (to preserve posture
/// continuity), then falls back to `POSE_READY`, yaw-aligned seed, and `POSE_HOME` if needed.
pub fn solve_ik_multi_seed(q_current: [f32; NUM_JOINTS], target: Pose, cfg: IkConfig) -> IkResult {
    let first = solve_ik_dls(q_current, target, cfg);
    if first.converged {
        return first;
    }

    let base_yaw = target.position.y.atan2(target.position.x);
    let yaw_seed = [
        base_yaw.clamp(FANUC_M10IA_JOINTS[0].lower, FANUC_M10IA_JOINTS[0].upper),
        0.45,
        -0.35,
        0.0,
        -1.05,
        0.0,
    ];
    let high_elbow_seed = [
        base_yaw.clamp(FANUC_M10IA_JOINTS[0].lower, FANUC_M10IA_JOINTS[0].upper),
        0.15,
        -0.75,
        0.0,
        -0.95,
        0.0,
    ];

    let mut best = first;
    for seed in [yaw_seed, POSE_READY, high_elbow_seed, POSE_HOME] {
        let candidate = solve_ik_dls(seed, target, cfg);
        let better = (candidate.converged && !best.converged)
            || (candidate.converged == best.converged
                && (candidate.pos_error_m + 0.2 * candidate.rot_error_rad)
                    < (best.pos_error_m + 0.2 * best.rot_error_rad));
        if better {
            best = candidate;
            if best.converged {
                break;
            }
        }
    }
    best
}

/// 6x6 linear solve `A x = b` via Gaussian elimination with partial pivoting.
fn solve_6x6(mut a: [[f32; 6]; 6], b: &mut [f32; 6]) -> Option<[f32; 6]> {
    for k in 0..6 {
        let mut pivot_row = k;
        let mut pivot_val = a[k][k].abs();
        for r in (k + 1)..6 {
            let v = a[r][k].abs();
            if v > pivot_val {
                pivot_val = v;
                pivot_row = r;
            }
        }
        if pivot_val < 1e-10 {
            return None;
        }
        if pivot_row != k {
            a.swap(k, pivot_row);
            b.swap(k, pivot_row);
        }
        let diag = a[k][k];
        for r in (k + 1)..6 {
            let factor = a[r][k] / diag;
            a[r][k] = 0.0;
            for c in (k + 1)..6 {
                a[r][c] -= factor * a[k][c];
            }
            b[r] -= factor * b[k];
        }
    }
    let mut x = [0.0_f32; 6];
    for k in (0..6).rev() {
        let mut sum = b[k];
        for c in (k + 1)..6 {
            sum -= a[k][c] * x[c];
        }
        x[k] = sum / a[k][k];
    }
    Some(x)
}

/// Exact determinant of a 6x6 matrix via Gaussian elimination with partial pivoting.
fn det_6x6(mut a: [[f32; 6]; 6]) -> f32 {
    let mut det = 1.0_f32;
    for k in 0..6 {
        let mut pivot_row = k;
        let mut pivot_val = a[k][k].abs();
        for r in (k + 1)..6 {
            let v = a[r][k].abs();
            if v > pivot_val {
                pivot_val = v;
                pivot_row = r;
            }
        }
        if pivot_val < 1e-12 {
            return 0.0;
        }
        if pivot_row != k {
            a.swap(k, pivot_row);
            det = -det;
        }
        let diag = a[k][k];
        det *= diag;
        for r in (k + 1)..6 {
            let factor = a[r][k] / diag;
            for c in (k + 1)..6 {
                a[r][c] -= factor * a[k][c];
            }
        }
    }
    det
}
