//! Simulated Industrial Hardware-in-the-Loop (HIL) Sensor Suite:
//! 1. Overhead RGB-D Vision Camera (Hand-Eye transform, FOV occlusion, Gaussian pose noise,
//!    and depth-based obstacle detection — replacing ground-truth "God-view" coordinates).
//! 2. Electric Servo Gripper Feedback (jaw stroke in mm, motor current in A, grasp & slip detection).
//! 3. End-Effector 6-Axis Force/Torque (F/T) Sensor (payload weight, inertial & contact forces,
//!    force-overload collision guard).
//! 4. Safety PLC / Light Curtain / Photoelectric Presence DI (hardware STO interlock).
//!
//! **Industry classification: SIM-TO-REAL HARDWARE ABSTRACTION LAYER**
//! On physical hardware, these structs are populated from real drivers (`realsense2_camera`,
//! `gripper_controllers`, `admittance_controller` / F/T EtherCAT slave, Safety PLC `gpio_controllers`)
//! without changing the upper-layer Task FSM or HMI.

use crate::model::{BASE_ELEVATION_M, CONVEYOR_Y_CENTER, CONVEYOR_Y_HALF_W, TABLE_TOP_Z_ROS};
use crate::safety::OBSTACLE_WALL_BOX;
use glam::Vec3;
use serde::{Deserialize, Serialize};

/// Overhead RGB-D camera mounting position in ROS `base_link` (Z-up) coordinates.
pub const CAMERA_POS_ROS: Vec3 = Vec3::new(0.80, 0.0, 1.62);

/// Simulated overhead RGB-D camera pinhole intrinsics (`640x480`, aligned RGB + Depth, ~63° HFOV).
pub const CAM_WIDTH: f32 = 640.0;
pub const CAM_HEIGHT: f32 = 480.0;
pub const CAM_FX: f32 = 520.0;
pub const CAM_FY: f32 = 520.0;
pub const CAM_CX: f32 = 320.0;
pub const CAM_CY: f32 = 240.0;

/// Transform a 3D point from ROS `base_link` into `camera_color_optical_frame`:
/// +Z_cam points straight down (-Z_base), +X_cam points right (-Y_base), +Y_cam points down (-X_base).
/// Determinant of rotation matrix R_cam<-base is +1 (proper right-handed frame).
pub fn base_to_camera_optical(p_base: Vec3) -> Vec3 {
    let rel = p_base - CAMERA_POS_ROS;
    Vec3::new(-rel.y, -rel.x, -rel.z)
}

/// Eye-to-Hand extrinsic transform `T_base<-cam`: transforms a 3D point in
/// `camera_color_optical_frame` back into robot `base_link` coordinates.
pub fn camera_optical_to_base(p_cam: Vec3) -> Vec3 {
    CAMERA_POS_ROS + Vec3::new(-p_cam.y, -p_cam.x, -p_cam.z)
}

/// Pinhole forward projection: `base_link` point -> `(pixel_u, pixel_v, depth_m, p_cam)`.
/// Returns `None` if behind the camera (`z_c <= 0.05`).
pub fn project_base_to_pixel(p_base: Vec3) -> Option<([f32; 2], f32, Vec3)> {
    let p_cam = base_to_camera_optical(p_base);
    if p_cam.z <= 0.05 {
        return None;
    }
    let u = CAM_CX + CAM_FX * (p_cam.x / p_cam.z);
    let v = CAM_CY + CAM_FY * (p_cam.y / p_cam.z);
    Some(([u, v], p_cam.z, p_cam))
}

/// Pinhole inverse projection (`K^-1`) + Eye-to-Hand extrinsic (`T_base<-cam`):
/// `(pixel_u, pixel_v, depth_m)` -> `(p_cam, p_base)`.
pub fn unproject_pixel_to_base(uv: [f32; 2], depth_m: f32) -> (Vec3, Vec3) {
    let x_c = (uv[0] - CAM_CX) * depth_m / CAM_FX;
    let y_c = (uv[1] - CAM_CY) * depth_m / CAM_FY;
    let p_cam = Vec3::new(x_c, y_c, depth_m);
    let p_base = camera_optical_to_base(p_cam);
    (p_cam, p_base)
}

/// Light curtain safety posts flanking the front operator access side of the workcell.
pub const LIGHT_CURTAIN_POST_A_ROS: Vec3 = Vec3::new(1.22, 0.72, 0.0);
pub const LIGHT_CURTAIN_POST_B_ROS: Vec3 = Vec3::new(1.22, -0.72, 0.0);

/// Force threshold (Newtons) that trips the F/T collision overload guard.
pub const FT_OVERLOAD_THRESHOLD_N: f32 = 25.0;

/// Workpiece nominal mass (kg) used by the 6-axis F/T sensor payload model.
pub const WORKPIECE_MASS_KG: f32 = 0.43;

/// One workpiece detection produced by the overhead RGB-D vision pipeline.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VisionDetection {
    pub workpiece_id: usize,
    pub label: String,
    /// Detected 2D centroid `(u, v)` in pixels (`640x480`).
    pub pixel_uv: [f32; 2],
    /// Measured aligned depth `d = Z_c` in meters from camera optical center.
    pub depth_m: f32,
    /// Unprojected 3D position in `camera_color_optical_frame` (meters).
    pub cam_pos_m: Vec3,
    /// 2D pixel bounding box `[u_min, v_min, u_max, v_max]`.
    pub bbox_px: [f32; 4],
    /// Estimated 3D center in `base_link` via Hand-Eye transform (`T_base<-cam`).
    pub estimated_pos_ros: Vec3,
    /// Estimated planar orientation around `+Z_base` in radians (2D oriented bounding box / PCA).
    pub yaw_rad: f32,
    /// True if the robot wrist/arm currently blocks line-of-sight from the overhead camera.
    pub occluded: bool,
    /// Detection confidence (`0.0..=1.0`).
    pub confidence: f32,
}

/// Overhead RGB-D Vision System state.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VisionState {
    pub online: bool,
    pub noise_sigma_mm: f32,
    pub depth_obstacle_detected: bool,
    pub detections: Vec<VisionDetection>,
}

impl Default for VisionState {
    fn default() -> Self {
        Self {
            online: true,
            noise_sigma_mm: 1.5,
            depth_obstacle_detected: true,
            detections: Vec::new(),
        }
    }
}

/// Electric Servo Gripper closed-loop status (replaces blind time-delay grasp assumption).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GraspStatus {
    Open,
    Closing,
    /// Jaw stopped near workpiece width (~68 mm) with motor current above threshold.
    GraspVerified,
    /// Jaw closed past workpiece width (<15 mm) with low current — empty grasp or dropped part!
    EmptyOrSlip,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GripperFeedback {
    /// Measured jaw stroke in millimeters (`0.0` = fully closed, `85.0` = fully open).
    pub stroke_mm: f32,
    /// Measured servo motor current in Amperes.
    pub current_amp: f32,
    pub status: GraspStatus,
}

impl Default for GripperFeedback {
    fn default() -> Self {
        Self {
            stroke_mm: 85.0,
            current_amp: 0.15,
            status: GraspStatus::Open,
        }
    }
}

/// End-effector 6-axis Force/Torque (F/T) sensor reading in `base_link` / tool frame.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct WrenchReading {
    /// Force `[Fx, Fy, Fz]` in Newtons.
    pub force_n: [f32; 3],
    /// Torque `[Tx, Ty, Tz]` in N·m.
    pub torque_nm: [f32; 3],
    pub contact_detected: bool,
    pub overload_fault: bool,
}

impl WrenchReading {
    pub fn force_magnitude(self) -> f32 {
        Vec3::from_array(self.force_n).length()
    }
}

/// Safety PLC & Workcell Digital I/O snapshot (hardware STO + light curtain + tray sensors).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SafetyPlcState {
    /// Infrared light curtain clear (`false` = human/object breached front plane -> hardware STO!).
    pub light_curtain_breached: bool,
    /// Hardware Safe Torque Off active (true = drive power cut by Safety PLC).
    pub sto_active: bool,
    /// 3 Inbound + 3 Outbound photoelectric presence sensors (`DI_0..DI_5`).
    pub tray_presence_di: [bool; 6],
}

impl Default for SafetyPlcState {
    fn default() -> Self {
        Self {
            light_curtain_breached: false,
            sto_active: false,
            tray_presence_di: [true, true, true, false, false, false],
        }
    }
}

/// Operator-controlled HIL fault injection switches for live demonstrations & testing.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct SensorFaultInjection {
    pub camera_offline: bool,
    pub light_curtain_breach: bool,
    pub ft_collision_spike: bool,
    pub force_slip_drop: bool,
}

/// Motorized conveyor belt incremental rotary encoder feedback (for Dynamic Line Tracking).
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ConveyorEncoderState {
    pub enabled: bool,
    pub running: bool,
    /// Effective belt velocity along `+X_base` in m/s (`0.0` when paused or Safety PLC STO active).
    pub speed_mps: f32,
    /// Cumulative encoder displacement in meters.
    pub encoder_pos_m: f32,
    /// Incremental encoder pulse count (`10_000` PPR/m -> `0.1 mm` linear resolution).
    pub encoder_ticks: i64,
}

/// Complete HIL sensor snapshot updated deterministically at 120 Hz.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SensorSuiteState {
    pub vision: VisionState,
    pub gripper: GripperFeedback,
    pub wrench: WrenchReading,
    pub plc: SafetyPlcState,
    pub conveyor: ConveyorEncoderState,
    pub faults: SensorFaultInjection,
}

/// Deterministic zero-allocation pseudo-noise in `[-1, 1]` from `(tick, seed)` for reproducible CI.
fn det_noise(tick: u64, salt: u64) -> f32 {
    let mut x = tick
        .wrapping_mul(6364136223846793005)
        .wrapping_add(salt.wrapping_mul(1442695040888963407));
    x ^= x >> 33;
    x = x.wrapping_mul(0xff51afd7ed558ccd);
    x ^= x >> 33;
    (x & 0xFFFF) as f32 / 32767.5 - 1.0
}

/// Check if point `blocker` (with radius `r`) occludes the camera ray `CAMERA_POS_ROS -> target`.
pub fn ray_occluded_by_sphere(cam: Vec3, target: Vec3, blocker: Vec3, radius: f32) -> bool {
    let ab = target - cam;
    let len_sq = ab.length_squared();
    if len_sq < 1e-6 {
        return false;
    }
    let t = ((blocker - cam).dot(ab) / len_sq).clamp(0.05, 0.98);
    let closest = cam + ab * t;
    (blocker - closest).length() < radius
}

/// Update all simulated industrial sensors from true physical workcell state.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_sensors(
    suite: &mut SensorSuiteState,
    tick: u64,
    tcp_pos: Vec3,
    tool0_pos: Vec3,
    tcp_accel_approx: Vec3,
    gripper_opening: f32,
    gripper_target: f32,
    obstacle_present_in_world: bool,
    held_workpiece: bool,
    workpiece_inputs: &[(usize, &str, Vec3, f32, bool, bool)], // (id, label, pos, yaw_rad, grasped, placed_outbound)
) {
    // 1. Overhead RGB-D Vision Camera (Hand-Eye estimate + occlusion + depth obstacle scan)
    suite.vision.online = !suite.faults.camera_offline;
    suite.vision.depth_obstacle_detected = suite.vision.online && obstacle_present_in_world;

    if suite.vision.online {
        let sigma_m = suite.vision.noise_sigma_mm * 0.001;
        let prev_map: Vec<VisionDetection> = suite.vision.detections.clone();
        suite.vision.detections.clear();

        // Update measurement noise at ~15 Hz (every 8 fixed ticks) to mimic real RGB-D framerate.
        let frame_bucket = tick / 8;
        for &(id, label, true_pos, true_yaw, grasped, _placed) in workpiece_inputs {
            let occluded = grasped
                || ray_occluded_by_sphere(CAMERA_POS_ROS, true_pos, tool0_pos, 0.056)
                || ray_occluded_by_sphere(CAMERA_POS_ROS, true_pos, tcp_pos, 0.048);

            let prev_det = prev_map.iter().find(|d| d.workpiece_id == id);

            let det = if occluded {
                if let Some(prev) = prev_det {
                    let mut held = prev.clone();
                    held.occluded = true;
                    held.confidence = 0.35;
                    held
                } else {
                    let (uv, d, p_cam) = project_base_to_pixel(true_pos)
                        .unwrap_or(([CAM_CX, CAM_CY], 1.0, Vec3::Z));
                    VisionDetection {
                        workpiece_id: id,
                        label: label.to_string(),
                        pixel_uv: uv,
                        depth_m: d,
                        cam_pos_m: p_cam,
                        bbox_px: [uv[0] - 12.0, uv[1] - 12.0, uv[0] + 12.0, uv[1] + 12.0],
                        estimated_pos_ros: true_pos,
                        yaw_rad: true_yaw,
                        occluded: true,
                        confidence: 0.35,
                    }
                }
            } else {
                // Full simulated RGB-D pipeline:
                // 1) Forward-project true 3D workpiece -> pixel (u, v) + depth d + 2D orientation
                // 2) Add realistic sub-pixel, depth & angle noise (sigma_uv ~0.6 px, sigma_d ~1.5 mm, sigma_yaw ~0.8 deg)
                // 3) Unproject with pinhole intrinsics K^-1 -> P_cam
                // 4) Apply Eye-to-Hand extrinsic T_base<-cam -> P_base
                let (true_uv, true_d, _) = project_base_to_pixel(true_pos)
                    .unwrap_or(([CAM_CX, CAM_CY], 1.0, Vec3::Z));
                let sigma_px = (sigma_m / true_d.max(0.2)) * CAM_FX;
                let noisy_uv = [
                    true_uv[0] + det_noise(frame_bucket, id as u64 * 17 + 1) * sigma_px,
                    true_uv[1] + det_noise(frame_bucket, id as u64 * 17 + 2) * sigma_px,
                ];
                let noisy_d =
                    (true_d + det_noise(frame_bucket, id as u64 * 17 + 3) * sigma_m * 1.25).max(0.1);
                let noisy_yaw = true_yaw + det_noise(frame_bucket, id as u64 * 17 + 4) * 0.014;
                let (p_cam, est_base) = unproject_pixel_to_base(noisy_uv, noisy_d);
                let half_px = (0.036 / noisy_d) * CAM_FX;
                VisionDetection {
                    workpiece_id: id,
                    label: label.to_string(),
                    pixel_uv: noisy_uv,
                    depth_m: noisy_d,
                    cam_pos_m: p_cam,
                    bbox_px: [
                        noisy_uv[0] - half_px,
                        noisy_uv[1] - half_px,
                        noisy_uv[0] + half_px,
                        noisy_uv[1] + half_px,
                    ],
                    estimated_pos_ros: est_base,
                    yaw_rad: noisy_yaw,
                    occluded: false,
                    confidence: 0.96,
                }
            };

            suite.vision.detections.push(det);
        }
    } else {
        suite.vision.detections.clear();
    }

    // 2. Electric Servo Gripper Closed-Loop Position (mm) & Current (A) Feedback
    let (stroke_mm, current_amp, status) = if held_workpiece && !suite.faults.force_slip_drop {
        // Jaws physically stopped against the 68 mm workpiece with holding torque current.
        let jitter = det_noise(tick / 4, 71) * 0.04;
        (68.0, (1.45 + jitter).max(0.1), GraspStatus::GraspVerified)
    } else if gripper_target < 0.25 && gripper_opening < 0.28 {
        // Closed all the way without hitting a workpiece (empty grasp or slip!).
        let jitter = det_noise(tick / 4, 73) * 0.02;
        (
            (gripper_opening * 85.0).min(12.0),
            (0.24 + jitter).max(0.05),
            GraspStatus::EmptyOrSlip,
        )
    } else if (gripper_opening - gripper_target).abs() > 0.05 && gripper_target < gripper_opening {
        (gripper_opening * 85.0, 0.65, GraspStatus::Closing)
    } else {
        (gripper_opening * 85.0, 0.14, GraspStatus::Open)
    };
    suite.gripper = GripperFeedback {
        stroke_mm,
        current_amp,
        status,
    };

    // 3. End-Effector 6-Axis Force/Torque (F/T) Sensor (weight + inertia + table contact + fault spike)
    let n_fx = det_noise(tick / 3, 101) * 0.12;
    let n_fy = det_noise(tick / 3, 102) * 0.12;
    let n_fz = det_noise(tick / 3, 103) * 0.18;

    let mut force = Vec3::new(n_fx, n_fy, n_fz);
    if held_workpiece {
        // Gravity load (-mg on Z) + inertial reaction (-m * a)
        force.z -= WORKPIECE_MASS_KG * 9.81;
        force -= tcp_accel_approx.clamp(Vec3::splat(-8.0), Vec3::splat(8.0)) * WORKPIECE_MASS_KG;
    }

    // Subtle contact reaction force when fingertips touch table or workpiece top surface.
    let contact_gap = tcp_pos.z - (TABLE_TOP_Z_ROS + 0.045);
    let mut contact_detected = false;
    if contact_gap < 0.008 && tcp_pos.x >= 0.42 && tcp_pos.x <= 1.16 && tcp_pos.y.abs() <= 0.68 {
        let press = (0.008 - contact_gap).clamp(0.0, 0.04);
        force.z += 2.8 + press * 450.0;
        contact_detected = true;
    }

    if suite.faults.ft_collision_spike {
        force += Vec3::new(16.5, -14.0, 22.0);
        contact_detected = true;
    }

    // Approximate wrist torque from lever arm `TCP_OFFSET_Z = 0.16 m`.
    let torque = Vec3::new(
        -force.y * 0.16 + det_noise(tick / 3, 104) * 0.015,
        force.x * 0.16 + det_noise(tick / 3, 105) * 0.015,
        det_noise(tick / 3, 106) * 0.01,
    );
    let overload_fault = force.length() > FT_OVERLOAD_THRESHOLD_N;
    suite.wrench = WrenchReading {
        force_n: force.to_array(),
        torque_nm: torque.to_array(),
        contact_detected,
        overload_fault,
    };

    // 4. Safety PLC (Light Curtain STO + 6 Photoelectric Presence DIs)
    let mut di = [false; 6];
    let inbound_slots = [
        Vec3::new(0.66, 0.34, TABLE_TOP_Z_ROS),
        Vec3::new(0.80, 0.34, TABLE_TOP_Z_ROS),
        Vec3::new(0.94, 0.34, TABLE_TOP_Z_ROS),
    ];
    let outbound_slots = [
        Vec3::new(0.66, -0.34, TABLE_TOP_Z_ROS),
        Vec3::new(0.80, -0.34, TABLE_TOP_Z_ROS),
        Vec3::new(0.94, -0.34, TABLE_TOP_Z_ROS),
    ];
    for &(_, _, pos, _, grasped, _) in workpiece_inputs {
        if grasped {
            continue;
        }
        if suite.conveyor.enabled {
            // Conveyor belt photoelectric gates: I1=Infeed, I2=Tracking Zone, I3=Downstream Exit
            if (pos.y - CONVEYOR_Y_CENTER).abs() <= CONVEYOR_Y_HALF_W + 0.03 {
                if (0.43..0.63).contains(&pos.x) {
                    di[0] = true;
                } else if (0.63..0.89).contains(&pos.x) {
                    di[1] = true;
                } else if (0.89..=1.15).contains(&pos.x) {
                    di[2] = true;
                }
            }
        } else {
            for (i, slot) in inbound_slots.iter().enumerate() {
                if (Vec3::new(pos.x, pos.y, 0.0) - Vec3::new(slot.x, slot.y, 0.0)).length() < 0.05 {
                    di[i] = true;
                }
            }
        }
        for (i, slot) in outbound_slots.iter().enumerate() {
            if (Vec3::new(pos.x, pos.y, 0.0) - Vec3::new(slot.x, slot.y, 0.0)).length() < 0.05 {
                di[3 + i] = true;
            }
        }
    }

    suite.plc = SafetyPlcState {
        light_curtain_breached: suite.faults.light_curtain_breach,
        sto_active: suite.faults.light_curtain_breach || overload_fault,
        tray_presence_di: di,
    };
}

/// Height of the overhead camera gantry above the Axiom floor (convenience helper).
pub fn camera_height_axiom() -> f32 {
    CAMERA_POS_ROS.z + BASE_ELEVATION_M
}

/// Obstacle center used by depth-camera scan readout.
pub fn obstacle_aabb_center() -> Vec3 {
    OBSTACLE_WALL_BOX.center()
}
