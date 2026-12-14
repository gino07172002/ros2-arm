//! Workcell objects (workpieces, trays, parallel gripper attachment) and the
//! Pick-and-Place Task Orchestration Finite State Machine (FSM).
//!
//! **Industry classification: IN-HOUSE CUSTOM CORE (Application / Task Orchestration)**
//! Off-the-shelf planners like MoveIt 2 solve *how to move from A to B*, whereas the
//! company's proprietary software owns *cell business logic*: approach/retreat offsets,
//! linear descent, gripper interlock timing, obstacle-aware routing, cycle counting,
//! and fault recovery.

use arm_kinematics::{
    concat_trajectories, forward_kinematics, plan_lin, plan_ptp, solve_ik_multi_seed,
    top_down_orientation, IkConfig, Pose, Trajectory, CONVEYOR_TOP_Z_ROS, CONVEYOR_TRACK_X_MAX,
    CONVEYOR_TRACK_X_MIN, CONVEYOR_X_MAX, CONVEYOR_X_MIN, CONVEYOR_Y_CENTER, CONVEYOR_Y_HALF_W,
    NUM_JOINTS, OBSTACLE_WALL_BOX, POSE_READY, TABLE_TOP_Z_ROS,
};
use glam::Vec3;
use serde::{Deserialize, Serialize};

pub const WORKPIECE_SIZE_M: f32 = 0.068;
pub const WORKPIECE_HALF_H: f32 = WORKPIECE_SIZE_M * 0.5;
pub const APPROACH_CLEARANCE_M: f32 = 0.16;

/// Toggleable motorized inbound conveyor belt state (with rotary encoder feedback).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ConveyorState {
    pub enabled: bool,
    pub running: bool,
    /// Belt velocity along `+X_base` in m/s (`0.02..=0.12`, default `0.06 m/s`).
    pub speed_mps: f32,
    /// Monotonic cumulative displacement measured by the incremental belt encoder (meters).
    pub encoder_pos_m: f32,
}

impl Default for ConveyorState {
    fn default() -> Self {
        Self {
            enabled: false,
            running: true,
            speed_mps: 0.06,
            encoder_pos_m: 0.0,
        }
    }
}

impl ConveyorState {
    pub fn effective_speed(&self, estop_active: bool) -> f32 {
        if self.enabled && self.running && !estop_active {
            self.speed_mps
        } else {
            0.0
        }
    }
}

/// Severity level for structured cell HMI event log entries.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EventSeverity {
    Info,
    Warn,
    Fault,
}

/// One timestamped operational/safety event shown in the HMI Event Log.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct EventEntry {
    pub sim_sec: f32,
    pub severity: EventSeverity,
    pub tag: &'static str,
    pub message: String,
}

/// One manipulable industrial workpiece resting on the inbound or outbound pallet.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Workpiece {
    pub id: usize,
    pub label: String,
    pub color: [f32; 3],
    pub position_ros: Vec3,
    /// Planar orientation around `+Z_base` in radians (measured by overhead RGB-D camera).
    pub yaw_rad: f32,
    pub home_pick_ros: Vec3,
    pub target_place_ros: Vec3,
    pub placed_at_outbound: bool,
    pub grasped: bool,
}

impl Workpiece {
    pub fn default_set() -> Vec<Self> {
        let z_rest = TABLE_TOP_Z_ROS + WORKPIECE_HALF_H;
        vec![
            Self {
                id: 0,
                label: "WP-01 Cobalt".into(),
                color: [0.18, 0.58, 0.92],
                position_ros: Vec3::new(0.66, 0.34, z_rest),
                yaw_rad: 0.0,
                home_pick_ros: Vec3::new(0.66, 0.34, z_rest),
                target_place_ros: Vec3::new(0.66, -0.34, z_rest),
                placed_at_outbound: false,
                grasped: false,
            },
            Self {
                id: 1,
                label: "WP-02 Copper".into(),
                color: [0.88, 0.44, 0.18],
                position_ros: Vec3::new(0.80, 0.34, z_rest),
                yaw_rad: 0.0,
                home_pick_ros: Vec3::new(0.80, 0.34, z_rest),
                target_place_ros: Vec3::new(0.80, -0.34, z_rest),
                placed_at_outbound: false,
                grasped: false,
            },
            Self {
                id: 2,
                label: "WP-03 Emerald".into(),
                color: [0.22, 0.80, 0.52],
                position_ros: Vec3::new(0.94, 0.34, z_rest),
                yaw_rad: 0.0,
                home_pick_ros: Vec3::new(0.94, 0.34, z_rest),
                target_place_ros: Vec3::new(0.94, -0.34, z_rest),
                placed_at_outbound: false,
                grasped: false,
            },
        ]
    }

    /// Scatter and rotate all 3 workpieces on the inbound tray within camera FOV
    /// (deterministic LCG hash from `seed`) to demonstrate live vision-guided SE(2) grasping!
    pub fn randomize_inbound(workpieces: &mut [Self], seed: u64) {
        let z_rest = TABLE_TOP_Z_ROS + WORKPIECE_HALF_H;
        let mut s = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let mut next_f = || -> f32 {
            s = s
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((s >> 32) as u32 as f32 / u32::MAX as f32) * 2.0 - 1.0
        };

        // Keep each workpiece inside its own longitudinal X lane (guaranteed >= 102 mm spacing).
        for wp in workpieces.iter_mut() {
            let dx = next_f() * 0.018;
            let dy = next_f() * 0.065;
            let yaw = next_f() * 0.62; // ~ +/- 35.5 deg
            wp.position_ros = Vec3::new(
                (wp.home_pick_ros.x + dx).clamp(0.60, 1.00),
                (wp.home_pick_ros.y + dy).clamp(0.24, 0.44),
                z_rest,
            );
            wp.yaw_rad = yaw;
            wp.placed_at_outbound = false;
            wp.grasped = false;
        }
    }

    /// Place all 3 workpieces onto the motorized inbound conveyor belt at well-spaced intervals
    /// (`X = 0.50, 0.70, 0.90 m`). If `randomize` is true, adds realistic lateral & yaw scatter.
    pub fn conveyor_batch(workpieces: &mut [Self], seed: u64, randomize: bool) {
        let z_belt = CONVEYOR_TOP_Z_ROS + WORKPIECE_HALF_H;
        let mut s = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let mut next_f = || -> f32 {
            s = s
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((s >> 32) as u32 as f32 / u32::MAX as f32) * 2.0 - 1.0
        };
        let xs = [0.50_f32, 0.70, 0.90];
        for (i, wp) in workpieces.iter_mut().enumerate() {
            let dy = if randomize { next_f() * 0.045 } else { 0.0 };
            let yaw = if randomize { next_f() * 0.58 } else { 0.0 };
            wp.position_ros = Vec3::new(
                xs[i % xs.len()],
                (CONVEYOR_Y_CENTER + dy).clamp(
                    CONVEYOR_Y_CENTER - CONVEYOR_Y_HALF_W + 0.045,
                    CONVEYOR_Y_CENTER + CONVEYOR_Y_HALF_W - 0.045,
                ),
                z_belt,
            );
            wp.yaw_rad = yaw;
            wp.placed_at_outbound = false;
            wp.grasped = false;
        }
    }
}

/// Advance the motorized conveyor belt by `dt` seconds and transport ungrasped inbound workpieces.
/// Returns the effective belt velocity (m/s), which drops to `0.0` immediately on Safety PLC STO.
pub fn step_conveyor(
    conveyor: &mut ConveyorState,
    workpieces: &mut [Workpiece],
    dt: f32,
    estop_active: bool,
) -> f32 {
    let eff_v = conveyor.effective_speed(estop_active);
    if !conveyor.enabled || eff_v.abs() < 1e-6 {
        return 0.0;
    }

    let dx = eff_v * dt;
    conveyor.encoder_pos_m += dx;
    let z_belt = CONVEYOR_TOP_Z_ROS + WORKPIECE_HALF_H;
    let x_wrap_max = CONVEYOR_X_MAX - 0.05;
    let x_infeed = CONVEYOR_X_MIN + 0.05;

    let mut wrapped_ids = Vec::new();
    for wp in workpieces.iter_mut() {
        if !wp.grasped
            && !wp.placed_at_outbound
            && (wp.position_ros.y - CONVEYOR_Y_CENTER).abs() <= CONVEYOR_Y_HALF_W + 0.03
        {
            wp.position_ros.x += dx;
            wp.position_ros.z = z_belt;
            if wp.position_ros.x > x_wrap_max {
                wrapped_ids.push(wp.id);
            }
        }
    }

    // Wrap parts cleanly back to upstream infeed without ever colliding with another part.
    for id in wrapped_ids {
        let mut target_x = x_infeed;
        for _ in 0..4 {
            let crowded = workpieces.iter().any(|other| {
                other.id != id
                    && !other.grasped
                    && !other.placed_at_outbound
                    && (other.position_ros.x - target_x).abs() < 0.16
            });
            if !crowded {
                break;
            }
            target_x -= 0.04;
        }
        if let Some(wp) = workpieces.iter_mut().find(|w| w.id == id) {
            wp.position_ros.x = target_x.max(CONVEYOR_X_MIN + 0.03);
            wp.position_ros.z = z_belt;
        }
    }

    eff_v
}

/// Explicit industrial Pick-and-Place FSM states.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TaskPhase {
    Idle,
    MovePrePick,
    DescendPick,
    GraspClose,
    LiftPick,
    Transit,
    DescendPlace,
    ReleaseOpen,
    LiftPlace,
    ReturnReady,
    Fault,
}

impl TaskPhase {
    pub fn label(self) -> &'static str {
        match self {
            Self::Idle => "IDLE (待命)",
            Self::MovePrePick => "1/9 PRE-PICK (移動至取料上方)",
            Self::DescendPick => "2/9 LIN DESCEND (直線下降對位)",
            Self::GraspClose => "3/9 GRASP INTERLOCK (夾爪閉合夾取)",
            Self::LiftPick => "4/9 LIN LIFT (垂直安全抬升)",
            Self::Transit => "5/9 TRANSIT (避障跨區移載)",
            Self::DescendPlace => "6/9 LIN PLACE (直線下降放置)",
            Self::ReleaseOpen => "7/9 RELEASE INTERLOCK (夾爪釋放)",
            Self::LiftPlace => "8/9 LIN RETRACT (垂直退離)",
            Self::ReturnReady => "9/9 RETURN READY (回待命姿態)",
            Self::Fault => "FAULT (異常停止)",
        }
    }

    pub fn progress(self) -> f32 {
        match self {
            Self::Idle => 0.0,
            Self::MovePrePick => 0.11,
            Self::DescendPick => 0.22,
            Self::GraspClose => 0.33,
            Self::LiftPick => 0.44,
            Self::Transit => 0.58,
            Self::DescendPlace => 0.72,
            Self::ReleaseOpen => 0.82,
            Self::LiftPlace => 0.91,
            Self::ReturnReady => 0.98,
            Self::Fault => 0.0,
        }
    }
}

/// Active Pick-and-Place job tracking.
#[derive(Clone, Debug)]
pub struct PickPlaceJob {
    pub phase: TaskPhase,
    pub workpiece_id: usize,
    pub pick_pos: Vec3,
    pub pick_yaw_rad: f32,
    pub place_pos: Vec3,
    /// True when dynamically tracking a workpiece riding the motorized conveyor belt.
    pub tracking_conveyor: bool,
    /// Conveyor encoder position (m) sampled when vision locked `pick_pos`.
    pub pick_enc_m: f32,
    /// Elapsed / total duration for 120 Hz synchronized tracking descent.
    pub track_elapsed_sec: f32,
    pub track_duration_sec: f32,
    pub continuous: bool,
    pub dwell_timer: f32,
    pub completed_cycles: u32,
    pub cycle_elapsed_sec: f32,
    pub last_cycle_time_sec: Option<f32>,
    pub total_cycle_time_sec: f32,
    pub last_note: String,
}

impl PickPlaceJob {
    pub fn avg_cycle_time_sec(&self) -> Option<f32> {
        if self.completed_cycles > 0 && self.total_cycle_time_sec > 0.0 {
            Some(self.total_cycle_time_sec / self.completed_cycles as f32)
        } else {
            None
        }
    }

    pub fn record_cycle_complete(&mut self) {
        self.completed_cycles += 1;
        if self.cycle_elapsed_sec > 0.2 {
            self.last_cycle_time_sec = Some(self.cycle_elapsed_sec);
            self.total_cycle_time_sec += self.cycle_elapsed_sec;
        }
        self.cycle_elapsed_sec = 0.0;
    }
}

impl Default for PickPlaceJob {
    fn default() -> Self {
        Self {
            phase: TaskPhase::Idle,
            workpiece_id: 0,
            pick_pos: Vec3::ZERO,
            pick_yaw_rad: 0.0,
            place_pos: Vec3::ZERO,
            tracking_conveyor: false,
            pick_enc_m: 0.0,
            track_elapsed_sec: 0.0,
            track_duration_sec: 0.85,
            continuous: false,
            dwell_timer: 0.0,
            completed_cycles: 0,
            cycle_elapsed_sec: 0.0,
            last_cycle_time_sec: None,
            total_cycle_time_sec: 0.0,
            last_note: "Ready for command".into(),
        }
    }
}

/// Choose the next workpiece for static-tray pick-and-place: moves Inbound -> Outbound first;
/// if all workpieces are already on Outbound, reverses Outbound -> Inbound for continuous demos.
pub fn select_next_transfer(workpieces: &[Workpiece]) -> Option<(usize, Vec3, Vec3)> {
    if let Some(wp) = workpieces.iter().find(|w| !w.placed_at_outbound) {
        return Some((wp.id, wp.position_ros, wp.target_place_ros));
    }
    if let Some(wp) = workpieces.iter().find(|w| w.placed_at_outbound) {
        return Some((wp.id, wp.position_ros, wp.home_pick_ros));
    }
    None
}

/// Choose the best catchable workpiece on the moving conveyor belt (FIFO priority within the
/// reachable dynamic tracking window so the arm intercepts it before the downstream exit).
/// Returns `None` once all workpieces have been placed onto the Outbound pallet.
pub fn select_next_conveyor_transfer(
    workpieces: &[Workpiece],
    belt_speed_mps: f32,
) -> Option<(usize, Vec3, Vec3)> {
    let candidates: Vec<&Workpiece> = workpieces
        .iter()
        .filter(|w| !w.placed_at_outbound && !w.grasped)
        .collect();
    if candidates.is_empty() {
        return None;
    }

    // Require enough runway before `CONVEYOR_TRACK_X_MAX` to approach, descend, and close jaws.
    let lead_runway = (belt_speed_mps * 2.55).clamp(0.04, 0.36);
    let max_start_x = (CONVEYOR_TRACK_X_MAX - lead_runway).max(CONVEYOR_TRACK_X_MIN);

    // Prefer the most downstream workpiece that still has sufficient runway (FIFO line tracking).
    let chosen = candidates
        .iter()
        .copied()
        .filter(|w| w.position_ros.x <= max_start_x)
        .max_by(|a, b| a.position_ros.x.total_cmp(&b.position_ros.x))
        .or_else(|| {
            // Fallback: pick the most upstream workpiece (maximum remaining belt time).
            candidates
                .iter()
                .copied()
                .min_by(|a, b| a.position_ros.x.total_cmp(&b.position_ros.x))
        })?;

    Some((chosen.id, chosen.position_ros, chosen.target_place_ros))
}

/// Build an obstacle-aware local transit trajectory between two high approach poses
/// (used in Standalone Rust mode; in ROS 2 mode, MoveIt 2 OMPL plans this segment).
pub fn plan_local_transit(
    start_q: [f32; NUM_JOINTS],
    goal_pos: Vec3,
    goal_yaw_rad: f32,
    obstacle_enabled: bool,
    speed_scale: f32,
) -> Result<Trajectory, String> {
    let start_pos = forward_kinematics(start_q).tcp_pose().position;
    let rot = top_down_orientation(goal_yaw_rad);
    let goal_ik = solve_ik_multi_seed(start_q, Pose::new(goal_pos, rot), IkConfig::default());
    if !goal_ik.converged {
        return Err("Transit goal unreachable by IK".into());
    }

    let crosses_center = (start_pos.y > 0.0 && goal_pos.y < 0.0)
        || (start_pos.y < 0.0 && goal_pos.y > 0.0);

    if obstacle_enabled && crosses_center {
        // Compute a guaranteed clearance apex above `OBSTACLE_WALL_BOX.max.z`.
        let apex_z = (OBSTACLE_WALL_BOX.max.z + 0.26).max(start_pos.z + 0.16);
        let mid_x = (start_pos.x + goal_pos.x) * 0.5;
        let mid_pose = Pose::new(Vec3::new(mid_x, 0.0, apex_z), rot);
        let mid_ik = solve_ik_multi_seed(start_q, mid_pose, IkConfig::default());
        if !mid_ik.converged {
            return Err("Obstacle clearance apex unreachable".into());
        }
        let leg1 = plan_ptp(start_q, mid_ik.joints, speed_scale, "transit_up");
        let leg2 = plan_ptp(mid_ik.joints, goal_ik.joints, speed_scale, "transit_down");
        Ok(concat_trajectories("obstacle_avoid_transit", &[leg1, leg2]))
    } else {
        Ok(plan_ptp(start_q, goal_ik.joints, speed_scale, "direct_transit"))
    }
}

/// Plan the trajectory for a single standalone FSM phase.
pub fn plan_phase_trajectory(
    phase: TaskPhase,
    current_q: [f32; NUM_JOINTS],
    pick_pos: Vec3,
    pick_yaw_rad: f32,
    place_pos: Vec3,
    obstacle_enabled: bool,
    speed_scale: f32,
) -> Result<Option<Trajectory>, String> {
    let pick_rot = top_down_orientation(pick_yaw_rad);
    let place_rot = top_down_orientation(0.0);
    let grasp_z = pick_pos.z + 0.012;
    let place_z = place_pos.z + 0.015;
    let pre_pick = Vec3::new(pick_pos.x, pick_pos.y, grasp_z + APPROACH_CLEARANCE_M);
    let pre_place = Vec3::new(place_pos.x, place_pos.y, place_z + APPROACH_CLEARANCE_M);

    match phase {
        TaskPhase::MovePrePick => {
            let t = plan_local_transit(
                current_q,
                pre_pick,
                pick_yaw_rad,
                obstacle_enabled,
                speed_scale,
            )?;
            Ok(Some(t))
        }
        TaskPhase::DescendPick => {
            let target = Pose::new(Vec3::new(pick_pos.x, pick_pos.y, grasp_z), pick_rot);
            let t = plan_lin(current_q, target, speed_scale * 0.7, "lin_descend_pick")?;
            Ok(Some(t))
        }
        TaskPhase::LiftPick => {
            let t = plan_lin(
                current_q,
                Pose::new(pre_pick, pick_rot),
                speed_scale * 0.75,
                "lin_lift_pick",
            )?;
            Ok(Some(t))
        }
        TaskPhase::Transit => {
            let t = plan_local_transit(
                current_q,
                pre_place,
                0.0,
                obstacle_enabled,
                speed_scale,
            )?;
            Ok(Some(t))
        }
        TaskPhase::DescendPlace => {
            let target = Pose::new(Vec3::new(place_pos.x, place_pos.y, place_z), place_rot);
            let t = plan_lin(current_q, target, speed_scale * 0.7, "lin_descend_place")?;
            Ok(Some(t))
        }
        TaskPhase::LiftPlace => {
            let t = plan_lin(
                current_q,
                Pose::new(pre_place, place_rot),
                speed_scale * 0.75,
                "lin_lift_place",
            )?;
            Ok(Some(t))
        }
        TaskPhase::ReturnReady => Ok(Some(plan_ptp(
            current_q,
            POSE_READY,
            speed_scale,
            "return_ready",
        ))),
        TaskPhase::GraspClose | TaskPhase::ReleaseOpen | TaskPhase::Idle | TaskPhase::Fault => {
            Ok(None)
        }
    }
}
