//! Axiom Engine native plugin for the 6-DOF Industrial Robotic Arm Digital Twin.
//!
//! Registers capability `arm` v1, resource `arm.config`, full headless-testable actions,
//! and the 120 Hz `arm.controller` `RuntimeSystem`. Zero modifications to Axiom Engine (`../rust_learn`).

pub mod meshes;
pub mod ros_bridge;
pub mod ui_panel;
pub mod workcell;

use anyhow::{ensure, Result};
use arm_kinematics::{
    axiom_ray_to_ros, clamp_joints, evaluate_sensors, forward_kinematics, plan_lin, plan_ptp,
    quintic_scale, ros_point_to_axiom, ros_to_axiom_mat, solve_ik_dls, solve_ik_multi_seed,
    top_down_orientation, ConveyorEncoderState, FkResult, GraspStatus, IkConfig, Pose, SafetyLevel,
    SafetyReport, SafetySupervisor, SensorSuiteState, Trajectory, CAMERA_POS_ROS,
    CONVEYOR_TOP_Z_ROS, CONVEYOR_TRACK_X_MAX, CONVEYOR_TRACK_X_MIN, CONVEYOR_X_MAX, CONVEYOR_X_MIN,
    CONVEYOR_Y_CENTER, CONVEYOR_Y_HALF_W, LIGHT_CURTAIN_POST_A_ROS, LIGHT_CURTAIN_POST_B_ROS,
    NUM_JOINTS, OBSTACLE_WALL_BOX, POSE_HOME, POSE_READY, POSE_ZERO, TABLE_FOOTPRINT_MAX,
    TABLE_FOOTPRINT_MIN, TABLE_TOP_Z_ROS, TCP_OFFSET_Z, WORKSPACE_FENCE,
};
use axiom_core::SystemDescriptor;
use axiom_runtime::presentation::{DebugLine, Instance, MeshFrame, RenderFrame};
use axiom_runtime::ui::{Action, UiState};
use axiom_runtime::world::{
    ActionMap, Plugin, PointerKind, RuntimeRegistry, RuntimeState, RuntimeSystem, ScreenPointer,
    FIXED_DT,
};
use glam::{Mat4, Vec3};
use meshes::RobotMeshSet;
use ros_bridge::{RosBridgeClient, RosCommand, RosEvent};
use serde_json::{json, Value};
use std::any::Any;
use std::collections::{BTreeMap, VecDeque};
use std::sync::Mutex;
use std::time::Instant;
use ui_panel::{draw_arm_hud, ControlBackend, HudSnapshot, UiViewState};
use workcell::{
    plan_local_transit, plan_phase_trajectory, select_next_conveyor_transfer, select_next_transfer,
    step_conveyor, ConveyorState, EventEntry, EventSeverity, PickPlaceJob, TaskPhase, Workpiece,
    APPROACH_CLEARANCE_M, WORKPIECE_HALF_H, WORKPIECE_SIZE_M,
};

const MANIP_HISTORY_LEN: usize = 160;
const EVENT_LOG_MAX: usize = 18;
const DWELL_GRASP_SEC: f32 = 0.42;

fn tcp_planar_yaw(rot: glam::Quat) -> f32 {
    let x_dir = rot * Vec3::X;
    x_dir.y.atan2(x_dir.x)
}

/// Native Axiom Engine plugin registering the robotic arm workcell.
pub struct ArmCellPlugin;

impl Plugin for ArmCellPlugin {
    fn id(&self) -> &str {
        "industrial.arm_cell"
    }

    fn register(&self, r: &mut RuntimeRegistry) {
        r.authoring.capabilities.insert("arm".into(), 1);
        r.authoring.resource(
            "arm.config",
            "arm",
            json!({
                "auto_connect_ros2": "bool (default true)",
                "obstacle_enabled": "bool (default true)",
                "speed_scale": "0.1..=1.0"
            }),
            |v| {
                ensure!(v.is_object(), "arm.config must be an object");
                if let Some(s) = v.get("speed_scale").and_then(Value::as_f64) {
                    ensure!((0.1..=1.0).contains(&s), "speed_scale must be 0.1..=1.0");
                }
                Ok(())
            },
        );

        let register_action = |r: &mut RuntimeRegistry, name: &str, schema: Value| {
            r.authoring.action(name, "arm", schema, |args| {
                ensure!(args.is_object() || args.is_null(), "args must be object or null");
                Ok(())
            });
        };

        register_action(r, "arm.set_joints", json!({"joints": "[f32;6]", "direct": "bool"}));
        register_action(
            r,
            "arm.move_pose",
            json!({"position": "[x,y,z]", "yaw_deg": "f32", "planner": "OMPL|PILZ_PTP|PILZ_LIN"}),
        );
        register_action(r, "arm.set_gripper", json!({"opening": "0..=1"}));
        register_action(r, "arm.dip_grip", json!({}));
        register_action(r, "arm.run_task", json!({"mode": "single|continuous|stop"}));
        register_action(r, "arm.set_obstacle", json!({"enabled": "bool"}));
        register_action(
            r,
            "arm.set_conveyor",
            json!({"enabled": "opt bool", "running": "opt bool", "speed_mps": "opt f32"}),
        );
        register_action(r, "arm.estop", json!({"active": "bool", "reason": "string"}));
        register_action(r, "arm.reset_workpieces", json!({}));
        register_action(r, "arm.randomize_workpieces", json!({"seed": "opt u64"}));
        register_action(r, "arm.set_backend", json!({"backend": "standalone|ros2"}));
        register_action(r, "arm.ros_connect", json!({"connect": "bool", "address": "opt string"}));
        register_action(r, "arm.launch_ros2", json!({}));
        register_action(r, "arm.set_speed", json!({"speed": "0.1..=1.0"}));
        register_action(r, "arm.home", json!({"pose": "ready|home|zero|pick_pre|place_pre"}));
        register_action(
            r,
            "arm.set_overlays",
            json!({"axes": "bool", "fence": "bool", "trajectory": "bool", "virtual_fence": "bool", "sensors_3d": "bool"}),
        );
        register_action(
            r,
            "arm.set_sensor_fault",
            json!({"camera_offline": "opt bool", "light_curtain_breach": "opt bool", "ft_collision_spike": "opt bool", "force_slip_drop": "opt bool", "clear_all": "opt bool"}),
        );
        register_action(r, "arm.inspect", json!({}));

        r.authoring.systems.insert(
            "arm.controller".into(),
            SystemDescriptor {
                id: "arm.controller".into(),
                capability: "arm".into(),
                phase: 8,
                reads: vec!["arm.config".into()],
                writes: vec![],
                after: vec![],
            },
        );

        r.factories.insert("arm.controller".into(), |state| {
            let cfg = state.compiled.source.resources.get("arm.config");
            let auto_connect = cfg
                .and_then(|v| v.get("auto_connect_ros2"))
                .and_then(Value::as_bool)
                .unwrap_or(true);
            let obstacle_enabled = cfg
                .and_then(|v| v.get("obstacle_enabled"))
                .and_then(Value::as_bool)
                .unwrap_or(true);
            let speed_scale = cfg
                .and_then(|v| v.get("speed_scale"))
                .and_then(Value::as_f64)
                .unwrap_or(0.65) as f32;
            let conveyor_enabled = cfg
                .and_then(|v| v.get("conveyor_enabled"))
                .and_then(Value::as_bool)
                .unwrap_or(false)
                || std::env::var("AXIOM_CONVEYOR")
                    .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
                    .unwrap_or(false);

            Ok(Box::new(ArmControllerSystem::new(
                auto_connect,
                obstacle_enabled,
                speed_scale,
                conveyor_enabled,
            )) as Box<dyn RuntimeSystem>)
        });
    }
}

pub struct ArmControllerSystem {
    joints: [f32; NUM_JOINTS],
    velocities: [f32; NUM_JOINTS],
    fk: FkResult,
    gripper_opening: f32,
    gripper_target: f32,
    speed_scale: f32,

    backend: ControlBackend,
    ros: RosBridgeClient,
    ros_preview_points: Vec<Vec3>,
    ros_was_executing: bool,
    ros_was_ready: bool,
    ros_launch_requested: bool,

    active_traj: Option<Trajectory>,
    traj_time: f32,
    last_target_pose: Option<Pose>,
    last_ik_note: String,

    safety: SafetySupervisor,
    last_safety: SafetyReport,
    obstacle_collision_ticks: u64,
    manip_history: VecDeque<f32>,

    workpieces: Vec<Workpiece>,
    conveyor: ConveyorState,
    job: PickPlaceJob,

    show_axes: bool,
    show_fence: bool,
    show_trajectory: bool,
    show_sensors_3d: bool,

    sensors: SensorSuiteState,
    fz_history: VecDeque<f32>,
    prev_tcp_pos: Vec3,
    prev_tcp_vel: Vec3,
    sensor_tick: u64,

    meshes: RobotMeshSet,
    ui_view: Mutex<UiViewState>,
    last_step_wall: Option<Instant>,
    grip_key_was_down: bool,
    estop_key_was_down: bool,
    pending_dip_retract: Option<(Vec3, f32, bool, f32)>,
    click_marker: Option<(Vec3, bool, f32)>,
    event_log: VecDeque<EventEntry>,
    randomize_counter: u64,
}

impl ArmControllerSystem {
    fn new(
        auto_connect_ros2: bool,
        obstacle_enabled: bool,
        speed_scale: f32,
        conveyor_enabled: bool,
    ) -> Self {
        let joints = POSE_READY;
        let fk = forward_kinematics(joints);
        let safety = SafetySupervisor {
            obstacle_enabled,
            ..Default::default()
        };
        let last_safety = safety.evaluate(joints, [0.0; NUM_JOINTS], &fk);
        let mut manip_history = VecDeque::with_capacity(MANIP_HISTORY_LEN);
        manip_history.push_back(last_safety.manipulability);
        let init_tcp = fk.tcp_pose().position;
        let mut fz_history = VecDeque::with_capacity(MANIP_HISTORY_LEN);
        fz_history.push_back(0.0);

        let mut workpieces = Workpiece::default_set();
        let conveyor = ConveyorState {
            enabled: conveyor_enabled,
            ..Default::default()
        };
        if conveyor_enabled {
            Workpiece::conveyor_batch(&mut workpieces, 77, true);
        }
        let mut sensors = SensorSuiteState {
            conveyor: ConveyorEncoderState {
                enabled: conveyor.enabled,
                running: conveyor.enabled && conveyor.running,
                speed_mps: conveyor.effective_speed(false),
                encoder_pos_m: conveyor.encoder_pos_m,
                encoder_ticks: 0,
            },
            ..Default::default()
        };
        let wp_inputs: Vec<(usize, &str, Vec3, f32, bool, bool)> = workpieces
            .iter()
            .map(|w| {
                (
                    w.id,
                    w.label.as_str(),
                    w.position_ros,
                    w.yaw_rad,
                    w.grasped,
                    w.placed_at_outbound,
                )
            })
            .collect();
        evaluate_sensors(
            &mut sensors,
            0,
            init_tcp,
            fk.tool0_pose().position,
            Vec3::ZERO,
            1.0,
            1.0,
            obstacle_enabled,
            false,
            &wp_inputs,
        );

        let mut event_log = VecDeque::with_capacity(EVENT_LOG_MAX);
        event_log.push_back(EventEntry {
            sim_sec: 0.0,
            severity: EventSeverity::Info,
            tag: "INIT",
            message: "Workcell ready · RGB-D Vision 3/3 locked".into(),
        });

        Self {
            joints,
            velocities: [0.0; NUM_JOINTS],
            fk,
            gripper_opening: 1.0,
            gripper_target: 1.0,
            speed_scale: speed_scale.clamp(0.1, 1.0),
            backend: ControlBackend::StandaloneRust,
            ros: RosBridgeClient::spawn(auto_connect_ros2),
            ros_preview_points: Vec::new(),
            ros_was_executing: false,
            ros_was_ready: false,
            ros_launch_requested: false,
            active_traj: None,
            traj_time: 0.0,
            last_target_pose: None,
            last_ik_note: String::new(),
            safety,
            last_safety,
            obstacle_collision_ticks: 0,
            manip_history,
            workpieces,
            conveyor,
            job: PickPlaceJob::default(),
            show_axes: true,
            show_fence: true,
            show_trajectory: true,
            show_sensors_3d: true,
            sensors,
            fz_history,
            prev_tcp_pos: init_tcp,
            prev_tcp_vel: Vec3::ZERO,
            sensor_tick: 0,
            meshes: RobotMeshSet::load_default(),
            ui_view: Mutex::new(UiViewState::default()),
            last_step_wall: None,
            grip_key_was_down: false,
            estop_key_was_down: false,
            pending_dip_retract: None,
            click_marker: None,
            event_log,
            randomize_counter: 0,
        }
    }

    fn push_event(&mut self, severity: EventSeverity, tag: &'static str, message: impl Into<String>) {
        if self.event_log.len() >= EVENT_LOG_MAX {
            self.event_log.pop_front();
        }
        self.event_log.push_back(EventEntry {
            sim_sec: self.sensor_tick as f32 * FIXED_DT,
            severity,
            tag,
            message: message.into(),
        });
    }

    fn refresh_kinematics(&mut self) {
        self.fk = forward_kinematics(self.joints);
        self.last_safety = self.safety.evaluate(self.joints, self.velocities, &self.fk);
        if self.manip_history.len() >= MANIP_HISTORY_LEN {
            self.manip_history.pop_front();
        }
        self.manip_history.push_back(self.last_safety.manipulability);
    }

    fn set_trajectory(&mut self, traj: Trajectory) {
        self.active_traj = Some(traj);
        self.traj_time = 0.0;
    }

    fn sync_grasped_workpieces(&mut self) {
        let tcp_pose = self.fk.tcp_pose();
        let tcp_pos = tcp_pose.position;
        let tcp_yaw = tcp_planar_yaw(tcp_pose.rotation);
        let has_grasped = self.workpieces.iter().any(|w| w.grasped);

        // Attach nearest workpiece when gripper closes near it.
        if !has_grasped && self.gripper_opening < 0.30 {
            let mut best: Option<(usize, f32)> = None;
            for (idx, wp) in self.workpieces.iter().enumerate() {
                let d = (wp.position_ros - tcp_pos).length();
                if d < 0.095 && best.is_none_or(|(_, bd)| d < bd) {
                    best = Some((idx, d));
                }
            }
            if let Some((idx, _)) = best {
                self.workpieces[idx].grasped = true;
            }
        }

        // Move attached workpiece with TCP, or release onto table surface when gripper opens
        // (or if operator injects a simulated gripper slip / empty-grasp fault).
        for wp in &mut self.workpieces {
            if wp.grasped {
                if self.sensors.faults.force_slip_drop
                    || (self.gripper_opening > 0.55 && self.gripper_target > 0.55)
                {
                    wp.grasped = false;
                    // Settle cleanly onto workbench top, never phasing inside the center obstacle wall.
                    wp.position_ros.x = wp
                        .position_ros
                        .x
                        .clamp(TABLE_FOOTPRINT_MIN[0] + 0.05, TABLE_FOOTPRINT_MAX[0] - 0.05);
                    wp.position_ros.y = wp
                        .position_ros
                        .y
                        .clamp(TABLE_FOOTPRINT_MIN[1] + 0.05, TABLE_FOOTPRINT_MAX[1] - 0.05);
                    if self.safety.obstacle_enabled
                        && wp.position_ros.x >= OBSTACLE_WALL_BOX.min.x - 0.045
                        && wp.position_ros.x <= OBSTACLE_WALL_BOX.max.x + 0.045
                        && wp.position_ros.y.abs() < OBSTACLE_WALL_BOX.max.y + 0.050
                    {
                        let side = if wp.position_ros.y >= 0.0 { 1.0 } else { -1.0 };
                        wp.position_ros.y = side * (OBSTACLE_WALL_BOX.max.y + 0.052);
                    }
                    let on_belt = self.conveyor.enabled
                        && (wp.position_ros.y - CONVEYOR_Y_CENTER).abs() <= CONVEYOR_Y_HALF_W + 0.03;
                    wp.position_ros.z = if on_belt {
                        CONVEYOR_TOP_Z_ROS + WORKPIECE_HALF_H
                    } else {
                        TABLE_TOP_Z_ROS + WORKPIECE_HALF_H
                    };
                    wp.placed_at_outbound = wp.position_ros.y < 0.0;
                } else {
                    wp.position_ros = tcp_pos + Vec3::new(0.0, 0.0, -0.010);
                    wp.yaw_rad = tcp_yaw;
                }
            }
        }
    }

    fn update_hil_sensors(&mut self) {
        self.update_hil_sensors_ex(false);
    }

    fn send_ros_sensor_telemetry(&self) {
        if !self.ros.status().connected {
            return;
        }
        let detected_positions = self
            .sensors
            .vision
            .detections
            .iter()
            .map(|d| d.estimated_pos_ros.to_array())
            .collect();
        let detected_items = self
            .sensors
            .vision
            .detections
            .iter()
            .map(|d| {
                [
                    d.workpiece_id as f32,
                    d.estimated_pos_ros.x,
                    d.estimated_pos_ros.y,
                    d.estimated_pos_ros.z,
                    d.yaw_rad,
                ]
            })
            .collect();
        self.ros.send(RosCommand::SensorTelemetry {
            vision_online: self.sensors.vision.online,
            detected_positions,
            detected_items,
            conveyor_enabled: self.conveyor.enabled,
            conveyor_speed: self.sensors.conveyor.speed_mps,
            conveyor_encoder_m: self.conveyor.encoder_pos_m,
            force_n: self.sensors.wrench.force_n,
            torque_nm: self.sensors.wrench.torque_nm,
            gripper_stroke_mm: self.sensors.gripper.stroke_mm,
            gripper_current_amp: self.sensors.gripper.current_amp,
            light_curtain_breached: self.sensors.plc.light_curtain_breached,
            sto_active: self.sensors.plc.sto_active,
            tray_di: self.sensors.plc.tray_presence_di,
        });
    }

    fn update_hil_sensors_ex(&mut self, force_ros_push: bool) {
        self.sensor_tick = self.sensor_tick.wrapping_add(1);
        let tcp_pos = self.fk.tcp_pose().position;
        let tool0_pos = self.fk.tool0_pose().position;
        let tcp_vel = (tcp_pos - self.prev_tcp_pos) / FIXED_DT;
        let tcp_acc = (tcp_vel - self.prev_tcp_vel) / FIXED_DT;
        self.prev_tcp_pos = tcp_pos;
        self.prev_tcp_vel = tcp_vel;

        let eff_v = self.conveyor.effective_speed(self.safety.estop_latched);
        self.sensors.conveyor = ConveyorEncoderState {
            enabled: self.conveyor.enabled,
            running: self.conveyor.enabled && self.conveyor.running && !self.safety.estop_latched,
            speed_mps: eff_v,
            encoder_pos_m: self.conveyor.encoder_pos_m,
            encoder_ticks: (self.conveyor.encoder_pos_m * 10_000.0).round() as i64,
        };

        let held = self.workpieces.iter().any(|w| w.grasped);
        let wp_inputs: Vec<(usize, &str, Vec3, f32, bool, bool)> = self
            .workpieces
            .iter()
            .map(|w| {
                (
                    w.id,
                    w.label.as_str(),
                    w.position_ros,
                    w.yaw_rad,
                    w.grasped,
                    w.placed_at_outbound,
                )
            })
            .collect();

        evaluate_sensors(
            &mut self.sensors,
            self.sensor_tick,
            tcp_pos,
            tool0_pos,
            tcp_acc,
            self.gripper_opening,
            self.gripper_target,
            self.safety.obstacle_enabled,
            held,
            &wp_inputs,
        );

        if self.fz_history.len() >= MANIP_HISTORY_LEN {
            self.fz_history.pop_front();
        }
        self.fz_history.push_back(self.sensors.wrench.force_n[2]);

        // Hardware Safety PLC STO interlock: Light Curtain breach or F/T collision overload
        // immediately latches E-Stop across BOTH local Rust and WSL2 ROS 2!
        if self.sensors.plc.sto_active && !self.safety.estop_latched {
            let reason = if self.sensors.plc.light_curtain_breached {
                "Safety PLC STO: 安全光柵偵測人員闖入！"
            } else {
                "Safety PLC STO: 6軸力感測器偵測碰撞過載 (>25N)！"
            };
            self.safety.trigger_estop(reason);
            self.active_traj = None;
            self.pending_dip_retract = None;
            self.velocities = [0.0; NUM_JOINTS];
            self.job.phase = TaskPhase::Fault;
            self.job.continuous = false;
            self.job.last_note = reason.to_string();
            self.push_event(EventSeverity::Fault, "STO", reason);
            if self.ros.status().connected {
                self.ros.send(RosCommand::Estop { active: true });
            }
            self.last_safety = self.safety.evaluate(self.joints, self.velocities, &self.fk);
        }

        // Closed-loop gripper slip detection during active Pick-and-Place carry phases.
        if matches!(
            self.job.phase,
            TaskPhase::LiftPick | TaskPhase::Transit | TaskPhase::DescendPlace
        ) && self.sensors.gripper.status == GraspStatus::EmptyOrSlip
        {
            self.active_traj = None;
            self.job.phase = TaskPhase::Fault;
            self.job.continuous = false;
            self.job.last_note =
                "GRASP FAULT: 夾爪行程 0mm / 電流過低（偵測夾空或工件滑脫），已中止搬運！".into();
            self.push_event(EventSeverity::Fault, "GRASP", "夾空／工件滑脫，中止搬運");
            if self.ros.status().connected {
                self.ros.send(RosCommand::Stop {});
            }
        }

        // Stream live HIL sensor topics to WSL2 ROS 2 at ~15 Hz (or immediately on forced batch/scene change).
        if force_ros_push || self.sensor_tick.is_multiple_of(8) {
            self.send_ros_sensor_telemetry();
        }
    }

    fn start_pick_place(&mut self, continuous: bool) -> Result<Value> {
        ensure!(!self.safety.estop_latched, "Cannot start task while E-Stop is latched");
        // Vision-guided interlock: refuse blind picking if the overhead RGB-D camera is offline!
        if !self.sensors.vision.online {
            self.job.phase = TaskPhase::Fault;
            self.job.continuous = false;
            self.job.last_note =
                "VISION FAULT: 頂置 RGB-D 相機離線，無法取得工件 6D 位姿！".into();
            self.push_event(EventSeverity::Fault, "VISION", "相機離線，拒絕盲抓");
            return Ok(json!({"started": false, "reason": "vision_offline"}));
        }

        let eff_belt_v = self.conveyor.effective_speed(self.safety.estop_latched);
        let (wp_id, true_pick_pos, place_pos, tracking_conveyor) = if self.conveyor.enabled {
            if let Some((id, p, q)) = select_next_conveyor_transfer(&self.workpieces, eff_belt_v) {
                (id, p, q, true)
            } else {
                // Outbound pallet is full (3/3): auto-feed a fresh batch onto the moving conveyor!
                self.randomize_counter = self.randomize_counter.wrapping_add(1);
                let seed = self.sensor_tick.wrapping_add(self.randomize_counter * 1013 + 7);
                Workpiece::conveyor_batch(&mut self.workpieces, seed, true);
                self.update_hil_sensors_ex(true);
                self.push_event(
                    EventSeverity::Info,
                    "CONVEYOR",
                    "出料盤滿載換盤，新一批 3 件工件進入輸送帶",
                );
                let Some((id, p, q)) = select_next_conveyor_transfer(&self.workpieces, eff_belt_v)
                else {
                    anyhow::bail!("no conveyor workpieces available");
                };
                (id, p, q, true)
            }
        } else {
            let Some((id, p, q)) = select_next_transfer(&self.workpieces) else {
                anyhow::bail!("no workpieces available");
            };
            (id, p, q, false)
        };
        // Use overhead RGB-D camera's Hand-Eye estimated coordinate & yaw (with realistic noise)
        // instead of cheating with ground-truth position!
        let (pick_pos, pick_yaw) = self
            .sensors
            .vision
            .detections
            .iter()
            .find(|d| d.workpiece_id == wp_id)
            .map_or((true_pick_pos, 0.0), |d| (d.estimated_pos_ros, d.yaw_rad));

        self.job.workpiece_id = wp_id;
        self.job.pick_pos = pick_pos;
        self.job.pick_yaw_rad = pick_yaw;
        self.job.place_pos = place_pos;
        self.job.tracking_conveyor = tracking_conveyor;
        self.job.pick_enc_m = self.conveyor.encoder_pos_m;
        self.job.track_elapsed_sec = 0.0;
        self.job.continuous = continuous;
        self.job.dwell_timer = 0.0;
        self.job.cycle_elapsed_sec = 0.0;
        self.gripper_target = 1.0;

        self.push_event(
            EventSeverity::Info,
            if tracking_conveyor { "TRACK" } else { "VISION" },
            format!(
                "WP-0{} 鎖定 ({:.0},{:+.0})mm θ={:+.1}°{}",
                wp_id + 1,
                pick_pos.x * 1000.0,
                pick_pos.y * 1000.0,
                pick_yaw.to_degrees(),
                if tracking_conveyor {
                    format!(" v={:.0}mm/s", eff_belt_v * 1000.0)
                } else {
                    String::new()
                }
            ),
        );

        if self.backend == ControlBackend::Ros2MoveIt {
            let st = self.ros.status();
            if !st.connected {
                self.job.phase = TaskPhase::Idle;
                self.job.last_note =
                    "WSL2 ROS 2 未連線：請先按「啟動 WSL2 ROS 2」或切回 Rust 自研 120Hz".into();
                return Ok(json!({"started": false, "reason": "ros2_not_connected"}));
            }
            if !st.moveit_ready {
                self.job.phase = TaskPhase::Idle;
                self.job.last_note =
                    "MoveIt 2 初始化中，請稍候 10~30 秒待綠燈就緒後再執行".into();
                return Ok(json!({"started": false, "reason": "moveit_initializing"}));
            }
            self.job.phase = TaskPhase::Transit;
            self.job.last_note = format!(
                "已送出 WP-0{} {} (θ={:+.1}°) 至 WSL2 MoveIt 2",
                wp_id + 1,
                if tracking_conveyor { "輸送帶動態攔截" } else { "Pick&Place" },
                pick_yaw.to_degrees()
            );
            self.ros.send(RosCommand::RunPickPlace {
                workpiece_id: wp_id,
                pick: pick_pos.to_array(),
                pick_yaw,
                place: place_pos.to_array(),
                speed: self.speed_scale,
                conveyor_speed: if tracking_conveyor { eff_belt_v } else { 0.0 },
                return_ready: !continuous,
            });
            return Ok(json!({"started": true, "backend": "ros2", "workpiece_id": wp_id}));
        }

        self.enter_standalone_phase(TaskPhase::MovePrePick);
        Ok(json!({"started": true, "backend": "standalone", "workpiece_id": wp_id}))
    }

    fn enter_standalone_phase(&mut self, phase: TaskPhase) {
        self.job.phase = phase;
        self.job.dwell_timer = 0.0;
        match phase {
            TaskPhase::GraspClose => {
                self.gripper_target = 0.0;
                self.active_traj = None;
                self.job.last_note = format!("Closing parallel gripper on WP-0{}", self.job.workpiece_id + 1);
            }
            TaskPhase::ReleaseOpen => {
                self.gripper_target = 1.0;
                self.active_traj = None;
                self.job.last_note = format!("Releasing WP-0{} onto pallet slot", self.job.workpiece_id + 1);
            }
            TaskPhase::Idle => {
                self.active_traj = None;
                self.job.last_note = format!("Cycle #{} complete", self.job.completed_cycles);
            }
            TaskPhase::Fault => {
                self.active_traj = None;
            }
            TaskPhase::MovePrePick if self.job.tracking_conveyor => {
                // Predictive 2-pass conveyor intercept: solve approach duration, then refine lead X
                // so the TCP arrives directly above the moving workpiece at exact t = dur!
                let eff_v = self.conveyor.effective_speed(self.safety.estop_latched);
                let grasp_z = self.job.pick_pos.z + 0.012;
                let pre_z = grasp_z + APPROACH_CLEARANCE_M;
                let cur_x = self.job.pick_pos.x + (self.conveyor.encoder_pos_m - self.job.pick_enc_m);
                let mut pred_x = (cur_x + eff_v * 1.15).clamp(CONVEYOR_TRACK_X_MIN, CONVEYOR_TRACK_X_MAX);
                let pass1 = plan_local_transit(
                    self.joints,
                    Vec3::new(pred_x, self.job.pick_pos.y, pre_z),
                    self.job.pick_yaw_rad,
                    self.safety.obstacle_enabled,
                    self.speed_scale,
                );
                if let Ok(t1) = &pass1 {
                    pred_x = (cur_x + eff_v * t1.duration())
                        .clamp(CONVEYOR_TRACK_X_MIN, CONVEYOR_TRACK_X_MAX);
                }
                match plan_local_transit(
                    self.joints,
                    Vec3::new(pred_x, self.job.pick_pos.y, pre_z),
                    self.job.pick_yaw_rad,
                    self.safety.obstacle_enabled,
                    self.speed_scale,
                )
                .or(pass1)
                {
                    Ok(traj) => {
                        self.job.last_note = format!(
                            "WP-0{} · 動態攔截前置點 X={:.0}mm ({:.2}s)",
                            self.job.workpiece_id + 1,
                            pred_x * 1000.0,
                            traj.duration()
                        );
                        self.set_trajectory(traj);
                    }
                    Err(err) => {
                        self.job.phase = TaskPhase::Fault;
                        self.job.last_note = format!("Conveyor intercept fault: {err}");
                        self.push_event(EventSeverity::Fault, "TRACK", err);
                        self.active_traj = None;
                    }
                }
            }
            TaskPhase::DescendPick if self.job.tracking_conveyor => {
                // Enter true 120 Hz real-time synchronized conveyor tracking descent!
                self.active_traj = None;
                self.job.track_elapsed_sec = 0.0;
                self.job.track_duration_sec = (0.72 / self.speed_scale).clamp(0.42, 1.05);
                self.job.last_note = format!(
                    "WP-0{} · 120Hz 同步追蹤下降 (Line Tracking)",
                    self.job.workpiece_id + 1
                );
            }
            TaskPhase::LiftPick if self.job.tracking_conveyor => {
                // Part is now grasped off the moving belt! Lift straight up from actual pickup XY.
                let actual_tcp = self.fk.tcp_pose().position;
                self.job.pick_pos = Vec3::new(actual_tcp.x, actual_tcp.y, self.job.pick_pos.z);
                self.job.tracking_conveyor = false;
                match plan_phase_trajectory(
                    TaskPhase::LiftPick,
                    self.joints,
                    self.job.pick_pos,
                    self.job.pick_yaw_rad,
                    self.job.place_pos,
                    self.safety.obstacle_enabled,
                    self.speed_scale,
                ) {
                    Ok(Some(traj)) => {
                        self.job.last_note = format!(
                            "WP-0{} · 動態夾取成功，垂直抬升 ({:.2}s)",
                            self.job.workpiece_id + 1,
                            traj.duration()
                        );
                        self.set_trajectory(traj);
                    }
                    Ok(None) => {}
                    Err(err) => {
                        self.job.phase = TaskPhase::Fault;
                        self.job.last_note = format!("Lift fault: {err}");
                        self.active_traj = None;
                    }
                }
            }
            _ => {
                match plan_phase_trajectory(
                    phase,
                    self.joints,
                    self.job.pick_pos,
                    self.job.pick_yaw_rad,
                    self.job.place_pos,
                    self.safety.obstacle_enabled,
                    self.speed_scale,
                ) {
                    Ok(Some(traj)) => {
                        self.job.last_note = format!(
                            "WP-0{} · {} ({:.2}s)",
                            self.job.workpiece_id + 1,
                            traj.label,
                            traj.duration()
                        );
                        self.set_trajectory(traj);
                    }
                    Ok(None) => {}
                    Err(err) => {
                        self.job.phase = TaskPhase::Fault;
                        self.job.last_note = format!("Planner fault: {err}");
                        self.push_event(EventSeverity::Fault, "PLAN", err);
                        self.active_traj = None;
                    }
                }
            }
        }
    }

    fn advance_standalone_fsm(&mut self, traj_finished: bool) {
        match self.job.phase {
            TaskPhase::Idle | TaskPhase::Fault => {}
            TaskPhase::GraspClose => {
                self.job.dwell_timer += FIXED_DT;
                if self.job.dwell_timer >= DWELL_GRASP_SEC {
                    if self.sensors.gripper.status != GraspStatus::GraspVerified {
                        self.job.phase = TaskPhase::Fault;
                        self.job.continuous = false;
                        self.job.last_note =
                            "GRASP VERIFY FAILED: 夾爪閉合後未達標（夾空或滑脫），拒絕起吊！".into();
                        self.push_event(EventSeverity::Fault, "GRASP", "夾持驗證失敗，拒絕起吊");
                    } else {
                        self.push_event(
                            EventSeverity::Info,
                            "GRASP",
                            format!(
                                "WP-0{} 確認 {:.0}mm / {:.2}A",
                                self.job.workpiece_id + 1,
                                self.sensors.gripper.stroke_mm,
                                self.sensors.gripper.current_amp
                            ),
                        );
                        self.enter_standalone_phase(TaskPhase::LiftPick);
                    }
                }
            }
            TaskPhase::ReleaseOpen => {
                self.job.dwell_timer += FIXED_DT;
                if self.job.dwell_timer >= DWELL_GRASP_SEC {
                    self.enter_standalone_phase(TaskPhase::LiftPlace);
                }
            }
            phase => {
                if !traj_finished {
                    return;
                }
                let next = match phase {
                    TaskPhase::MovePrePick => TaskPhase::DescendPick,
                    TaskPhase::DescendPick => TaskPhase::GraspClose,
                    TaskPhase::LiftPick => TaskPhase::Transit,
                    TaskPhase::Transit => TaskPhase::DescendPlace,
                    TaskPhase::DescendPlace => TaskPhase::ReleaseOpen,
                    TaskPhase::LiftPlace => {
                        if self.job.continuous {
                            // Continuous industrial flow: skip idle ReturnReady stop and transition directly to next pick!
                            let elapsed = self.job.cycle_elapsed_sec;
                            self.job.record_cycle_complete();
                            self.push_event(
                                EventSeverity::Info,
                                "CYCLE",
                                format!(
                                    "第 {} 件完成 (WP-0{} · {:.1}s)",
                                    self.job.completed_cycles,
                                    self.job.workpiece_id + 1,
                                    elapsed
                                ),
                            );
                            let _ = self.start_pick_place(true);
                            return;
                        }
                        TaskPhase::ReturnReady
                    }
                    TaskPhase::ReturnReady => {
                        let elapsed = self.job.cycle_elapsed_sec;
                        self.job.record_cycle_complete();
                        self.push_event(
                            EventSeverity::Info,
                            "CYCLE",
                            format!(
                                "第 {} 件完成 (WP-0{} · {:.1}s)",
                                self.job.completed_cycles,
                                self.job.workpiece_id + 1,
                                elapsed
                            ),
                        );
                        if self.job.continuous {
                            // Re-enter via `start_pick_place` so continuous cycles ALWAYS re-verify
                            // overhead camera online status & read fresh vision detections!
                            let _ = self.start_pick_place(true);
                            return;
                        }
                        TaskPhase::Idle
                    }
                    _ => TaskPhase::Idle,
                };
                self.enter_standalone_phase(next);
            }
        }
    }

    fn move_to_pose_cmd(&mut self, pos: Vec3, yaw_deg: f32, planner: &str) -> Result<Value> {
        ensure!(!self.safety.estop_latched, "E-Stop is latched");
        let target = Pose::new(pos, top_down_orientation(yaw_deg.to_radians()));
        self.last_target_pose = Some(target);
        self.job.phase = TaskPhase::Idle;
        self.job.continuous = false;

        if self.backend == ControlBackend::Ros2MoveIt {
            let st = self.ros.status();
            if !st.connected {
                self.last_ik_note =
                    "WSL2 ROS 2 未連線：請先按「啟動 WSL2 ROS 2」或切回 Rust 自研 120Hz".into();
                return Ok(json!({"sent": false, "reason": "ros2_not_connected"}));
            }
            if !st.moveit_ready {
                self.last_ik_note = "MoveIt 2 仍在初始化中，請待綠燈就緒後再執行".into();
                return Ok(json!({"sent": false, "reason": "moveit_initializing"}));
            }
            let wall_lifted = self.safety.obstacle_enabled
                && (0.50..=1.12).contains(&pos.x)
                && pos.y.abs() <= 0.11
                && pos.z < 0.94;
            self.ros
                .send(RosCommand::plan_pose(planner, target, self.speed_scale));
            if wall_lifted {
                self.click_marker = Some((Vec3::new(pos.x, pos.y, 0.95), true, 1.8));
                self.last_ik_note =
                    "目標位於障礙隔板內，ROS 2 自動抬升至安全越障高度 Z=950mm".into();
            } else {
                self.click_marker = Some((pos, true, 1.5));
                self.last_ik_note = format!("已送出 {planner} 目標至 WSL2 MoveIt 2 規劃執行");
            }
            return Ok(json!({"sent": true, "backend": "ros2", "planner": planner}));
        }

        let traj_res = match planner {
            "PILZ_LIN" | "LIN" => plan_lin(self.joints, target, self.speed_scale, "lin_move")
                .or_else(|_| {
                    let ik = solve_ik_multi_seed(self.joints, target, IkConfig::default());
                    if ik.converged {
                        Ok(plan_ptp(self.joints, ik.joints, self.speed_scale, "ptp_fallback"))
                    } else {
                        Err("Target unreachable by DLS IK".into())
                    }
                }),
            "OMPL" => plan_local_transit(
                self.joints,
                target.position,
                yaw_deg.to_radians(),
                self.safety.obstacle_enabled,
                self.speed_scale,
            ),
            _ => {
                let ik = solve_ik_multi_seed(self.joints, target, IkConfig::default());
                if ik.converged {
                    Ok(plan_ptp(self.joints, ik.joints, self.speed_scale, "ptp_move"))
                } else {
                    Err(format!(
                        "IK did not converge (err={:.1}mm)",
                        ik.pos_error_m * 1000.0
                    ))
                }
            }
        };

        match traj_res {
            Ok(traj) => {
                // Enforce independent SafetySupervisor path check before executing!
                if let Err(reason) = self.safety.trajectory_is_safe(&traj) {
                    self.click_marker = Some((pos, false, 1.8));
                    self.last_ik_note = reason.clone();
                    self.push_event(EventSeverity::Warn, "SAFETY", reason.clone());
                    return Ok(json!({"planned": false, "blocked": true, "error": reason}));
                }
                let dur = traj.duration();
                self.click_marker = Some((pos, true, 1.5));
                self.last_ik_note = format!("Local {planner} planned ({dur:.2}s)");
                self.set_trajectory(traj);
                Ok(json!({"planned": true, "duration": dur}))
            }
            Err(err) => {
                self.click_marker = Some((pos, false, 1.8));
                self.last_ik_note = err.clone();
                Ok(json!({"planned": false, "error": err}))
            }
        }
    }

    fn dip_grip_cmd(&mut self) -> Result<Value> {
        ensure!(!self.safety.estop_latched, "E-Stop is latched");
        let tcp = self.fk.tcp_pose().position;
        let held_id = self.workpieces.iter().find(|w| w.grasped).map(|w| w.id);
        let close = held_id.is_none();

        // Pick target XY & orientation: if closing near a workpiece, align cleanly with vision yaw!
        let (target_xy, target_yaw, wp_id) = if close {
            let nearest = self
                .workpieces
                .iter()
                .filter(|w| !w.grasped)
                .map(|w| {
                    (
                        w.id,
                        w.position_ros,
                        w.yaw_rad,
                        (Vec3::new(w.position_ros.x, w.position_ros.y, 0.0)
                            - Vec3::new(tcp.x, tcp.y, 0.0))
                        .length(),
                    )
                })
                .min_by(|a, b| a.3.total_cmp(&b.3));
            if let Some((id, pos, yaw, _dist_xy)) = nearest.filter(|(_, _, _, d)| *d < 0.14) {
                let est = self
                    .sensors
                    .vision
                    .detections
                    .iter()
                    .find(|d| d.workpiece_id == id)
                    .map_or((pos, yaw), |d| (d.estimated_pos_ros, d.yaw_rad));
                ([est.0.x, est.0.y], est.1, Some(id))
            } else {
                ([tcp.x, tcp.y], tcp_planar_yaw(self.fk.tcp_pose().rotation), None)
            }
        } else {
            ([tcp.x, tcp.y], 0.0, held_id)
        };

        let on_belt = self.conveyor.enabled
            && (target_xy[1] - CONVEYOR_Y_CENTER).abs() <= CONVEYOR_Y_HALF_W + 0.03;
        let surf_z = if on_belt {
            CONVEYOR_TOP_Z_ROS
        } else {
            TABLE_TOP_Z_ROS
        };
        let grasp_z = surf_z + WORKPIECE_HALF_H + if close { 0.012 } else { 0.015 };
        let retract_z = (tcp.z).max(surf_z + 0.16);
        self.job.phase = TaskPhase::Idle;
        self.job.continuous = false;

        if self.backend == ControlBackend::Ros2MoveIt {
            let st = self.ros.status();
            if !st.connected || !st.moveit_ready {
                self.last_ik_note = "WSL2 ROS 2 尚未就緒".into();
                return Ok(json!({"ok": false, "reason": "ros2_not_ready"}));
            }
            self.ros.send(RosCommand::DipGrip {
                target_xy,
                grasp_z,
                retract_z,
                yaw: target_yaw,
                close,
                workpiece_id: wp_id,
                speed: self.speed_scale,
            });
            self.last_ik_note = if close {
                "ROS 2: 直線下降夾取中 (Pilz LIN)...".into()
            } else {
                "ROS 2: 直線下降放置中 (Pilz LIN)...".into()
            };
            return Ok(json!({"ok": true, "backend": "ros2", "close": close}));
        }

        // Standalone Rust: LIN descend, toggle gripper after dwell, then LIN retract.
        let low = Pose::new(
            Vec3::new(target_xy[0], target_xy[1], grasp_z),
            top_down_orientation(target_yaw),
        );
        let traj: std::result::Result<Trajectory, String> =
            plan_lin(self.joints, low, self.speed_scale * 0.7, "dip_descend")
                .or_else(|_| {
                    let ik = solve_ik_multi_seed(self.joints, low, IkConfig::default());
                    if ik.converged {
                        Ok(plan_ptp(self.joints, ik.joints, self.speed_scale * 0.7, "dip_descend_ptp"))
                    } else {
                        Err("目標點超出工作範圍".into())
                    }
                });
        match traj {
            Ok(t) => {
                if let Err(reason) = self.safety.trajectory_is_safe(&t) {
                    self.click_marker = Some((low.position, false, 1.8));
                    self.last_ik_note = reason.clone();
                    self.push_event(EventSeverity::Warn, "SAFETY", reason.clone());
                    return Ok(json!({"ok": false, "blocked": true, "error": reason}));
                }
                self.pending_dip_retract = Some((
                    Vec3::new(target_xy[0], target_xy[1], retract_z),
                    target_yaw,
                    close,
                    0.0,
                ));
                self.set_trajectory(t);
                self.last_ik_note = if close {
                    "直線下降夾取中...".into()
                } else {
                    "直線下降放置中...".into()
                };
                Ok(json!({"ok": true, "close": close}))
            }
            Err(e) => {
                self.last_ik_note = e.clone();
                Ok(json!({"ok": false, "error": e}))
            }
        }
    }

    fn process_ros_events(&mut self, resumed_from_pause: bool) {
        // 1. Always read the latest real-time joint state & planned trajectory from overwrite mailboxes
        // (zero stale backlog even after Alt-Tab / long focus loss!).
        if self.backend == ControlBackend::Ros2MoveIt {
            if let Some(js) = self.ros.latest_joints() {
                self.joints = clamp_joints(js.joints);
                self.velocities = js.velocities;
            }
        }
        if let Some(points) = self.ros.take_latest_trajectory() {
            self.ros_preview_points = points
                .into_iter()
                .map(|q| forward_kinematics(q).tcp_pose().position)
                .collect();
        }

        // 2. Drain discrete control events (never dropped by joint_state traffic).
        for ev in self.ros.drain_events() {
            match ev {
                RosEvent::JointState { .. } | RosEvent::PlannedTrajectory { .. } | RosEvent::Pong { .. } => {}
                RosEvent::Gripper { opening } => {
                    if self.backend == ControlBackend::Ros2MoveIt {
                        self.gripper_target = opening.clamp(0.0, 1.0);
                        if resumed_from_pause {
                            self.gripper_opening = self.gripper_target;
                        }
                    }
                }
                RosEvent::WorkpieceGrasp {
                    workpiece_id,
                    grasped,
                    position,
                } => {
                    if self.backend == ControlBackend::Ros2MoveIt {
                        if let Some(wp) = self.workpieces.iter_mut().find(|w| w.id == workpiece_id) {
                            wp.grasped = grasped;
                            if !grasped {
                                if let Some(p) = position {
                                    let on_belt = self.conveyor.enabled
                                        && (p[1] - CONVEYOR_Y_CENTER).abs() <= CONVEYOR_Y_HALF_W + 0.03;
                                    let z_settle = if on_belt {
                                        CONVEYOR_TOP_Z_ROS + WORKPIECE_HALF_H
                                    } else {
                                        TABLE_TOP_Z_ROS + WORKPIECE_HALF_H
                                    };
                                    wp.position_ros = Vec3::new(p[0], p[1], z_settle);
                                } else {
                                    wp.position_ros.z = TABLE_TOP_Z_ROS + WORKPIECE_HALF_H;
                                }
                                wp.placed_at_outbound = wp.position_ros.y < 0.0;
                                if wp.placed_at_outbound {
                                    wp.yaw_rad = 0.0;
                                }
                            }
                        }
                    }
                }
                RosEvent::TaskProgress {
                    phase,
                    workpiece_id,
                    message,
                } => {
                    if self.backend == ControlBackend::Ros2MoveIt {
                        self.job.workpiece_id = workpiece_id;
                        self.job.phase = parse_task_phase(&phase);
                        if !message.is_empty() {
                            self.job.last_note = message;
                        }
                    }
                }
                RosEvent::TaskDone { ok, message, .. } => {
                    if self.backend == ControlBackend::Ros2MoveIt {
                        if ok {
                            let elapsed = self.job.cycle_elapsed_sec;
                            self.job.record_cycle_complete();
                            self.job.phase = TaskPhase::Idle;
                            self.job.last_note = message;
                            self.push_event(
                                EventSeverity::Info,
                                "ROS2",
                                format!(
                                    "第 {} 件完成 (MoveIt 2 · {:.1}s)",
                                    self.job.completed_cycles, elapsed
                                ),
                            );
                            if self.job.continuous {
                                let _ = self.start_pick_place(true);
                            }
                        } else {
                            self.job.phase = TaskPhase::Fault;
                            self.job.continuous = false;
                            self.push_event(EventSeverity::Fault, "ROS2", message.clone());
                            self.job.last_note = message;
                        }
                    }
                }
                RosEvent::Status {
                    moveit_ready,
                    state,
                    message,
                    ..
                } => {
                    if moveit_ready && !self.ros_was_ready {
                        self.ros_was_ready = true;
                        self.ros_launch_requested = false;
                        self.ros.send(RosCommand::SetObstacle {
                            enabled: self.safety.obstacle_enabled,
                        });
                        self.ros.send(RosCommand::SetConveyor {
                            enabled: self.conveyor.enabled,
                            speed: self.conveyor.effective_speed(self.safety.estop_latched),
                        });
                        self.send_ros_sensor_telemetry();
                    } else if !moveit_ready {
                        self.ros_was_ready = false;
                    }
                    if self.backend == ControlBackend::Ros2MoveIt {
                        let is_exec = state == "EXECUTING" || state == "PLANNING";
                        if !message.is_empty() && self.job.phase == TaskPhase::Idle {
                            self.last_ik_note = message;
                        }
                        self.ros_was_executing = is_exec;
                    }
                }
            }
        }
    }
}

impl RuntimeSystem for ArmControllerSystem {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn checkpoint_supported(&self) -> bool {
        true
    }

    fn uses_screen_pointer(&self) -> bool {
        true
    }

    fn input_lost(&mut self) {
        if let Ok(mut v) = self.ui_view.lock() {
            v.ros_jog_draft = None;
        }
    }

    fn screen_pointer(&mut self, _state: &mut RuntimeState, pointer: &ScreenPointer) -> Result<()> {
        // Right-click on the 3D workcell table sets an immediate Cartesian IK target!
        // (Left-drag is reserved for Axiom's smooth `camera.follow` orbit rig.)
        if pointer.kind != PointerKind::SecondaryDown || self.safety.estop_latched {
            return Ok(());
        }
        let (orig, dir) = axiom_ray_to_ros(
            Vec3::from_array(pointer.origin),
            Vec3::from_array(pointer.direction),
        );
        if dir.z.abs() < 1e-4 {
            return Ok(());
        }
        let target_z = if pointer.additive {
            // Shift + Right-Click: move directly down to grasp height!
            TABLE_TOP_Z_ROS + WORKPIECE_HALF_H + 0.012
        } else {
            TABLE_TOP_Z_ROS + 0.10
        };
        let t = (target_z - orig.z) / dir.z;
        if t <= 0.0 || t > 20.0 {
            return Ok(());
        }
        let mut hit = orig + dir * t;
        if hit.x >= TABLE_FOOTPRINT_MIN[0]
            && hit.x <= TABLE_FOOTPRINT_MAX[0]
            && hit.y >= TABLE_FOOTPRINT_MIN[1]
            && hit.y <= TABLE_FOOTPRINT_MAX[1]
        {
            if self.conveyor.enabled
                && (hit.y - CONVEYOR_Y_CENTER).abs() <= CONVEYOR_Y_HALF_W + 0.03
            {
                hit.z = if pointer.additive {
                    CONVEYOR_TOP_Z_ROS + WORKPIECE_HALF_H + 0.012
                } else {
                    CONVEYOR_TOP_Z_ROS + 0.10
                };
            }
            // If gripper is open and user right-clicks right over a workpiece, snap XY + yaw cleanly
            // to the vision-detected workpiece center so pressing G / Close grabs it!
            let mut snap_yaw_deg = 0.0_f32;
            let holding = self.workpieces.iter().any(|w| w.grasped);
            if !holding {
                if let Some(wp) = self.workpieces.iter().find(|w| {
                    let dx = w.position_ros.x - hit.x;
                    let dy = w.position_ros.y - hit.y;
                    (dx * dx + dy * dy).sqrt() < 0.075
                }) {
                    hit.x = wp.position_ros.x;
                    hit.y = wp.position_ros.y;
                    snap_yaw_deg = wp.yaw_rad.to_degrees();
                    hit.z = if pointer.additive {
                        wp.position_ros.z + 0.012
                    } else {
                        wp.position_ros.z + 0.035
                    };
                }
            }
            if let Ok(mut v) = self.ui_view.lock() {
                v.cart_target_pos = hit.to_array();
                v.cart_target_yaw_deg = snap_yaw_deg;
            }
            let _ = self.move_to_pose_cmd(hit, snap_yaw_deg, "OMPL");
        }
        Ok(())
    }

    fn command(
        &mut self,
        _state: &mut RuntimeState,
        capability: &str,
        action: &str,
        args: &Value,
    ) -> Option<Result<Value>> {
        if capability != "arm" {
            return None;
        }
        Some(match action {
            "set_joints" => (|| {
                ensure!(!self.safety.estop_latched, "E-Stop is latched");
                let arr = args["joints"]
                    .as_array()
                    .ok_or_else(|| anyhow::anyhow!("expected joints array[6]"))?;
                ensure!(arr.len() == NUM_JOINTS, "expected 6 joint values");
                let mut target = [0.0_f32; NUM_JOINTS];
                for (i, v) in arr.iter().enumerate() {
                    target[i] = v.as_f64().unwrap_or(0.0) as f32;
                }
                let target = clamp_joints(target);
                let direct = args["direct"].as_bool().unwrap_or(false);
                self.job.phase = TaskPhase::Idle;
                self.job.continuous = false;

                if self.backend == ControlBackend::Ros2MoveIt {
                    let st = self.ros.status();
                    if !st.connected || !st.moveit_ready {
                        self.last_ik_note =
                            "WSL2 ROS 2 尚未就緒：請先按「啟動 WSL2 ROS 2」待綠燈亮起".into();
                        return Ok(json!({"sent": false, "reason": "ros2_not_ready"}));
                    }
                    self.ros.send(RosCommand::PlanJoints {
                        planner: "PILZ_PTP".into(),
                        joints: target,
                        speed: self.speed_scale,
                    });
                } else if direct {
                    // SafetySupervisor hard-block on direct joint jog: never allow sliders to
                    // push the arm into the workbench, floor, obstacle wall, or outside virtual fence!
                    if self.safety.pose_is_safe(self.joints) {
                        if let Err(reason) = self.safety.check_pose_reason(target) {
                            self.last_ik_note = reason.clone();
                            return Ok(json!({"joints": self.joints, "blocked": true, "error": reason}));
                        }
                    }
                    self.active_traj = None;
                    self.pending_dip_retract = None;
                    self.joints = target;
                    self.velocities = [0.0; NUM_JOINTS];
                    self.refresh_kinematics();
                } else {
                    let traj = plan_ptp(self.joints, target, self.speed_scale, "joint_ptp");
                    if let Err(reason) = self.safety.trajectory_is_safe(&traj) {
                        self.last_ik_note = reason.clone();
                        self.push_event(EventSeverity::Warn, "SAFETY", reason.clone());
                        return Ok(json!({"joints": self.joints, "blocked": true, "error": reason}));
                    }
                    self.set_trajectory(traj);
                }
                Ok(json!({"joints": target}))
            })(),
            "move_pose" => (|| {
                let p = args["position"]
                    .as_array()
                    .ok_or_else(|| anyhow::anyhow!("expected position [x,y,z]"))?;
                ensure!(p.len() == 3, "position must have 3 floats");
                let pos = Vec3::new(
                    p[0].as_f64().unwrap_or(0.75) as f32,
                    p[1].as_f64().unwrap_or(0.0) as f32,
                    p[2].as_f64().unwrap_or(0.65) as f32,
                );
                let yaw_deg = args["yaw_deg"].as_f64().unwrap_or(0.0) as f32;
                let planner = args["planner"].as_str().unwrap_or("OMPL");
                self.move_to_pose_cmd(pos, yaw_deg, planner)
            })(),
            "set_gripper" => {
                let opening = args["opening"].as_f64().unwrap_or(1.0) as f32;
                self.gripper_target = opening.clamp(0.0, 1.0);
                if self.backend == ControlBackend::Ros2MoveIt && self.ros.status().connected {
                    self.ros.send(RosCommand::SetGripper {
                        opening: self.gripper_target,
                    });
                }
                Ok(json!({"opening": self.gripper_target}))
            }
            "dip_grip" => self.dip_grip_cmd(),
            "run_task" => {
                let mode = args["mode"].as_str().unwrap_or("single");
                if mode == "stop" {
                    self.job.phase = TaskPhase::Idle;
                    self.job.continuous = false;
                    self.active_traj = None;
                    self.job.last_note = "Task stopped by operator".into();
                    if self.ros.status().connected {
                        self.ros.send(RosCommand::Stop {});
                    }
                    Ok(json!({"stopped": true}))
                } else {
                    let continuous = mode == "continuous"
                        || args["continuous"].as_bool().unwrap_or(false);
                    self.start_pick_place(continuous)
                }
            }
            "set_obstacle" => {
                let enabled = args["enabled"].as_bool().unwrap_or(true);
                self.safety.obstacle_enabled = enabled;
                if self.ros.status().connected {
                    self.ros.send(RosCommand::SetObstacle { enabled });
                }
                self.refresh_kinematics();
                Ok(json!({"obstacle_enabled": enabled}))
            }
            "set_conveyor" => {
                let prev_enabled = self.conveyor.enabled;
                if let Some(en) = args["enabled"].as_bool() {
                    self.conveyor.enabled = en;
                }
                if let Some(run) = args["running"].as_bool() {
                    self.conveyor.running = run;
                }
                if let Some(spd) = args["speed_mps"].as_f64() {
                    self.conveyor.speed_mps = (spd as f32).clamp(0.015, 0.14);
                }

                if self.conveyor.enabled != prev_enabled {
                    self.active_traj = None;
                    self.pending_dip_retract = None;
                    self.job.phase = TaskPhase::Idle;
                    self.job.continuous = false;
                    self.job.tracking_conveyor = false;
                    self.job.cycle_elapsed_sec = 0.0;
                    self.gripper_target = 1.0;
                    if self.ros.status().connected {
                        self.ros.send(RosCommand::Stop {});
                    }
                    if self.conveyor.enabled {
                        self.conveyor.running = true;
                        Workpiece::conveyor_batch(&mut self.workpieces, 1, false);
                        self.job.last_note = format!(
                            "已切換至動態輸送帶模式 (v={:.0} mm/s)，按 Pick&Place 啟動動態追蹤抓取",
                            self.conveyor.speed_mps * 1000.0
                        );
                        self.push_event(
                            EventSeverity::Info,
                            "CONVEYOR",
                            format!(
                                "啟用移動輸送帶追蹤 (v={:.0} mm/s)",
                                self.conveyor.speed_mps * 1000.0
                            ),
                        );
                    } else {
                        self.workpieces = Workpiece::default_set();
                        self.job.last_note = "已切回靜態入料盤模式".into();
                        self.push_event(EventSeverity::Info, "CELL", "切回靜態入料盤模式");
                    }
                }
                if self.ros.status().connected {
                    self.ros.send(RosCommand::SetConveyor {
                        enabled: self.conveyor.enabled,
                        speed: self.conveyor.effective_speed(self.safety.estop_latched),
                    });
                }
                self.update_hil_sensors_ex(true);
                Ok(json!({
                    "enabled": self.conveyor.enabled,
                    "running": self.conveyor.running,
                    "speed_mps": self.conveyor.speed_mps,
                }))
            }
            "estop" => {
                let active = args["active"].as_bool().unwrap_or(true);
                if active {
                    let reason = args["reason"]
                        .as_str()
                        .unwrap_or("Operator E-Stop activated");
                    self.safety.trigger_estop(reason);
                    self.active_traj = None;
                    self.pending_dip_retract = None;
                    self.velocities = [0.0; NUM_JOINTS];
                    self.job.phase = TaskPhase::Fault;
                    self.job.continuous = false;
                    self.job.last_note = reason.to_string();
                    self.push_event(EventSeverity::Fault, "E-STOP", reason);
                } else {
                    // Clearing Safety PLC E-Stop also clears transient HIL fault injection latches.
                    self.sensors.faults.light_curtain_breach = false;
                    self.sensors.faults.ft_collision_spike = false;
                    self.sensors.faults.force_slip_drop = false;
                    self.safety.reset_estop();
                    if self.job.phase == TaskPhase::Fault {
                        self.job.phase = TaskPhase::Idle;
                        self.job.last_note = "Safety PLC & E-Stop cleared; system ready".into();
                    }
                    self.push_event(EventSeverity::Info, "E-STOP", "急停已解除，系統恢復待命");
                }
                if self.ros.status().connected {
                    self.ros.send(RosCommand::Estop { active });
                }
                self.refresh_kinematics();
                Ok(json!({"estop": active}))
            }
            "reset_workpieces" => {
                if self.conveyor.enabled {
                    Workpiece::conveyor_batch(&mut self.workpieces, 1, false);
                } else {
                    self.workpieces = Workpiece::default_set();
                }
                self.gripper_target = 1.0;
                self.active_traj = None;
                self.pending_dip_retract = None;
                self.job.phase = TaskPhase::Idle;
                self.job.continuous = false;
                self.job.tracking_conveyor = false;
                self.job.cycle_elapsed_sec = 0.0;
                self.job.last_note = if self.conveyor.enabled {
                    "Workpieces reset onto moving conveyor belt".into()
                } else {
                    "Workpieces reset to Inbound tray".into()
                };
                if self.ros.status().connected {
                    self.ros.send(RosCommand::Stop {});
                }
                self.update_hil_sensors_ex(true);
                self.push_event(
                    EventSeverity::Info,
                    "CELL",
                    if self.conveyor.enabled {
                        "重置 3 件工件回輸送帶起點"
                    } else {
                        "重置 3 件工件回標準入料盤格位"
                    },
                );
                Ok(json!({"reset": true}))
            }
            "randomize_workpieces" => {
                self.randomize_counter = self.randomize_counter.wrapping_add(1);
                let seed = args["seed"]
                    .as_u64()
                    .unwrap_or_else(|| self.sensor_tick.wrapping_add(self.randomize_counter * 977 + 13));
                if self.conveyor.enabled {
                    Workpiece::conveyor_batch(&mut self.workpieces, seed, true);
                } else {
                    Workpiece::randomize_inbound(&mut self.workpieces, seed);
                }
                self.gripper_target = 1.0;
                self.active_traj = None;
                self.pending_dip_retract = None;
                self.job.phase = TaskPhase::Idle;
                self.job.continuous = false;
                self.job.tracking_conveyor = false;
                self.job.cycle_elapsed_sec = 0.0;
                if self.ros.status().connected {
                    self.ros.send(RosCommand::Stop {});
                }
                self.update_hil_sensors_ex(true);
                let summary: Vec<String> = self
                    .workpieces
                    .iter()
                    .map(|w| format!("WP{}:{:+.0}°", w.id + 1, w.yaw_rad.to_degrees()))
                    .collect();
                let note = format!("已隨機偏移與旋轉入料盤工件 ({})，可按 Pick&Place 驗證視覺抓取", summary.join(" "));
                self.job.last_note = note.clone();
                self.push_event(EventSeverity::Info, "VISION", format!("隨機散佈工件 ({})", summary.join(" ")));
                Ok(json!({
                    "randomized": true,
                    "seed": seed,
                    "workpieces": self.workpieces.iter().map(|w| json!({
                        "id": w.id,
                        "pos": w.position_ros.to_array(),
                        "yaw_deg": w.yaw_rad.to_degrees(),
                    })).collect::<Vec<_>>(),
                }))
            }
            "set_backend" => {
                let b = args["backend"].as_str().unwrap_or("standalone");
                let prev = self.backend;
                self.backend = if b == "ros2" {
                    if !self.ros.status().connected {
                        self.ros.request_connect(None);
                    }
                    ControlBackend::Ros2MoveIt
                } else {
                    if prev == ControlBackend::Ros2MoveIt && self.ros.status().connected {
                        self.ros.send(RosCommand::Stop {});
                    }
                    ControlBackend::StandaloneRust
                };
                self.active_traj = None;
                self.pending_dip_retract = None;
                self.job.phase = TaskPhase::Idle;
                self.job.continuous = false;
                self.job.cycle_elapsed_sec = 0.0;
                self.push_event(
                    EventSeverity::Info,
                    "MODE",
                    format!("切換後端 -> {}", self.backend.as_str()),
                );
                Ok(json!({"backend": self.backend.as_str()}))
            }
            "ros_connect" => {
                let connect = args["connect"].as_bool().unwrap_or(true);
                if connect {
                    let addr = args["address"].as_str().map(str::to_string);
                    self.ros.request_connect(addr);
                    self.ros.send(RosCommand::SetObstacle {
                        enabled: self.safety.obstacle_enabled,
                    });
                } else {
                    self.ros.request_disconnect();
                    self.backend = ControlBackend::StandaloneRust;
                }
                Ok(json!({"connect": connect}))
            }
            "launch_ros2" => {
                let launched = spawn_wsl_ros2_terminal();
                self.ros_launch_requested = launched;
                self.ros.request_connect(None);
                self.backend = ControlBackend::Ros2MoveIt;
                self.job.last_note = if launched {
                    "已開啟 WSL2 ROS 2 終端視窗，正在啟動 MoveIt 2 + ros2_control（約需 20~40 秒）..."
                        .into()
                } else {
                    "無法自動開啟終端，請手動雙擊 Start ROS2 Stack.cmd".into()
                };
                Ok(json!({"launched": launched}))
            }
            "set_speed" => {
                let speed = args["speed"].as_f64().unwrap_or(0.65) as f32;
                self.speed_scale = speed.clamp(0.1, 1.0);
                Ok(json!({"speed": self.speed_scale}))
            }
            "home" => (|| {
                ensure!(!self.safety.estop_latched, "E-Stop is latched");
                let preset = args["pose"].as_str().unwrap_or("ready");
                self.job.phase = TaskPhase::Idle;
                self.job.continuous = false;
                match preset {
                    "pick_pre" => {
                        let p = Vec3::new(0.76, 0.34, TABLE_TOP_Z_ROS + WORKPIECE_HALF_H + APPROACH_CLEARANCE_M);
                        self.move_to_pose_cmd(p, 0.0, "OMPL")
                    }
                    "place_pre" => {
                        let p = Vec3::new(0.76, -0.34, TABLE_TOP_Z_ROS + WORKPIECE_HALF_H + APPROACH_CLEARANCE_M);
                        self.move_to_pose_cmd(p, 0.0, "OMPL")
                    }
                    _ => {
                        let goal = match preset {
                            "home" => POSE_HOME,
                            "zero" => POSE_ZERO,
                            _ => POSE_READY,
                        };
                        if self.backend == ControlBackend::Ros2MoveIt {
                            let st = self.ros.status();
                            if !st.connected || !st.moveit_ready {
                                self.job.last_note =
                                    "WSL2 ROS 2 尚未就緒：請先按「啟動 WSL2 ROS 2」待綠燈亮起"
                                        .into();
                                return Ok(json!({"sent": false, "reason": "ros2_not_ready"}));
                            }
                            self.ros.send(RosCommand::PlanJoints {
                                planner: "PILZ_PTP".into(),
                                joints: goal,
                                speed: self.speed_scale,
                            });
                        } else {
                            let traj = plan_ptp(self.joints, goal, self.speed_scale, preset);
                            self.set_trajectory(traj);
                        }
                        Ok(json!({"preset": preset}))
                    }
                }
            })(),
            "set_overlays" => {
                if let Some(v) = args["axes"].as_bool() {
                    self.show_axes = v;
                }
                if let Some(v) = args["fence"].as_bool() {
                    self.show_fence = v;
                }
                if let Some(v) = args["trajectory"].as_bool() {
                    self.show_trajectory = v;
                }
                if let Some(v) = args["virtual_fence"].as_bool() {
                    self.safety.virtual_fence_enabled = v;
                }
                if let Some(v) = args["sensors_3d"].as_bool() {
                    self.show_sensors_3d = v;
                }
                Ok(json!({"ok": true}))
            }
            "set_sensor_fault" => {
                if args["clear_all"].as_bool().unwrap_or(false) {
                    self.sensors.faults = Default::default();
                    if self.job.phase == TaskPhase::Fault && !self.safety.estop_latched {
                        self.job.phase = TaskPhase::Idle;
                        self.job.last_note = "All simulated sensor faults cleared".into();
                    }
                } else {
                    if let Some(v) = args["camera_offline"].as_bool() {
                        self.sensors.faults.camera_offline = v;
                    }
                    if let Some(v) = args["light_curtain_breach"].as_bool() {
                        self.sensors.faults.light_curtain_breach = v;
                    }
                    if let Some(v) = args["ft_collision_spike"].as_bool() {
                        self.sensors.faults.ft_collision_spike = v;
                    }
                    if let Some(v) = args["force_slip_drop"].as_bool() {
                        self.sensors.faults.force_slip_drop = v;
                    }
                }
                self.update_hil_sensors();
                Ok(json!({"faults": self.sensors.faults}))
            }
            "inspect" => Ok(self.inspect_snapshot()),
            other => Err(anyhow::anyhow!("unknown arm action '{other}'")),
        })
    }

    fn step(&mut self, _state: &mut RuntimeState, input: &ActionMap) {
        let now = Instant::now();
        let resumed_from_pause = self
            .last_step_wall
            .is_some_and(|prev| now.duration_since(prev).as_secs_f32() > 0.25);
        self.last_step_wall = Some(now);
        if resumed_from_pause {
            if let Ok(mut v) = self.ui_view.lock() {
                v.ros_jog_draft = None;
            }
        }

        // Edge-triggered keyboard shortcut `Space`: instant hardware-style Cat-1 E-Stop!
        let estop_down = input.pressed("estop_toggle");
        if estop_down && !self.estop_key_was_down && !self.safety.estop_latched {
            let reason = "Keyboard Spacebar E-Stop (Cat-1)";
            self.safety.trigger_estop(reason);
            self.active_traj = None;
            self.pending_dip_retract = None;
            self.velocities = [0.0; NUM_JOINTS];
            self.job.phase = TaskPhase::Fault;
            self.job.continuous = false;
            self.job.last_note = reason.into();
            self.push_event(EventSeverity::Fault, "E-STOP", reason);
            if self.ros.status().connected {
                self.ros.send(RosCommand::Estop { active: true });
            }
        }
        self.estop_key_was_down = estop_down;

        // Decay 3D right-click target reticle timer.
        if let Some((p, ok, ttl)) = self.click_marker {
            if ttl <= FIXED_DT {
                self.click_marker = None;
            } else {
                self.click_marker = Some((p, ok, ttl - FIXED_DT));
            }
        }

        // Edge-triggered keyboard shortcut `G`: toggle parallel gripper Open / Close in free move!
        let grip_down = input.pressed("grip_toggle");
        if grip_down && !self.grip_key_was_down && !self.safety.estop_latched {
            self.gripper_target = if self.gripper_target > 0.5 { 0.0 } else { 1.0 };
            if self.backend == ControlBackend::Ros2MoveIt && self.ros.status().connected {
                self.ros.send(RosCommand::SetGripper {
                    opening: self.gripper_target,
                });
            }
        }
        self.grip_key_was_down = grip_down;

        self.process_ros_events(resumed_from_pause);

        // Smooth parallel gripper actuation at 120 Hz.
        let grip_step = 2.8 * FIXED_DT;
        let diff = self.gripper_target - self.gripper_opening;
        if diff.abs() <= grip_step {
            self.gripper_opening = self.gripper_target;
        } else {
            self.gripper_opening += diff.signum() * grip_step;
        }

        // Step motorized conveyor belt (immediately halted by Safety PLC STO / E-Stop!).
        step_conveyor(
            &mut self.conveyor,
            &mut self.workpieces,
            FIXED_DT,
            self.safety.estop_latched,
        );

        if self.safety.estop_latched {
            self.velocities = [0.0; NUM_JOINTS];
            self.refresh_kinematics();
            self.sync_grasped_workpieces();
            self.update_hil_sensors();
            return;
        }

        if !matches!(self.job.phase, TaskPhase::Idle | TaskPhase::Fault) {
            self.job.cycle_elapsed_sec += FIXED_DT;
        }

        if self.backend == ControlBackend::StandaloneRust {
            let mut traj_done = false;
            if self.job.tracking_conveyor
                && matches!(self.job.phase, TaskPhase::DescendPick | TaskPhase::GraspClose)
            {
                // Real-time 120 Hz Dynamic Line Tracking (synchronized belt translation + descent / grasp!)
                let raw_tracked_x =
                    self.job.pick_pos.x + (self.conveyor.encoder_pos_m - self.job.pick_enc_m);
                if raw_tracked_x > CONVEYOR_X_MAX - 0.04 {
                    // Missed tracking window exit: safely re-target an upstream part!
                    self.push_event(
                        EventSeverity::Warn,
                        "TRACK",
                        "工件超出追蹤視窗末端，自動重新鎖定下一個上游工件",
                    );
                    let cont = self.job.continuous;
                    let _ = self.start_pick_place(cont);
                } else {
                    let grasp_z = self.job.pick_pos.z + 0.012;
                    let pre_z = grasp_z + APPROACH_CLEARANCE_M;
                    let target_z = if self.job.phase == TaskPhase::DescendPick {
                        self.job.track_elapsed_sec += FIXED_DT;
                        let u = (self.job.track_elapsed_sec / self.job.track_duration_sec.max(0.2))
                            .clamp(0.0, 1.0);
                        if u >= 1.0 {
                            traj_done = true;
                        }
                        pre_z + (grasp_z - pre_z) * quintic_scale(u)
                    } else {
                        grasp_z
                    };
                    let target_pose = Pose::new(
                        Vec3::new(raw_tracked_x, self.job.pick_pos.y, target_z),
                        top_down_orientation(self.job.pick_yaw_rad),
                    );
                    let ik = solve_ik_dls(
                        self.joints,
                        target_pose,
                        IkConfig {
                            max_iterations: 16,
                            ..IkConfig::default()
                        },
                    );
                    let mut next_q = self.joints;
                    let mut dq = [0.0_f32; NUM_JOINTS];
                    for i in 0..NUM_JOINTS {
                        let step_rad = (ik.joints[i] - self.joints[i]).clamp(-0.07, 0.07);
                        next_q[i] = self.joints[i] + step_rad;
                        dq[i] = step_rad / FIXED_DT;
                    }
                    let next_q = clamp_joints(next_q);
                    if self.safety.pose_is_safe(next_q) {
                        self.joints = next_q;
                        self.velocities = dq;
                    } else {
                        self.velocities = [0.0; NUM_JOINTS];
                    }
                }
            } else if let Some(traj) = &self.active_traj {
                self.traj_time += FIXED_DT;
                if let Some((q, dq, done)) = traj.sample(self.traj_time) {
                    self.joints = clamp_joints(q);
                    self.velocities = dq;
                    if done {
                        traj_done = true;
                    }
                }
            } else {
                self.velocities = [0.0; NUM_JOINTS];
            }
            if traj_done {
                self.active_traj = None;
                self.velocities = [0.0; NUM_JOINTS];
            }
            self.refresh_kinematics();
            if self.last_safety.obstacle_collision {
                self.obstacle_collision_ticks = self.obstacle_collision_ticks.saturating_add(1);
            }
            self.sync_grasped_workpieces();
            self.update_hil_sensors();
            // Handle standalone `dip_grip` dwell + vertical retract cleanly.
            if self.active_traj.is_none() {
                if let Some((retract_pos, retract_yaw, close, mut dwell)) = self.pending_dip_retract {
                    if dwell == 0.0 {
                        self.gripper_target = if close { 0.0 } else { 1.0 };
                    }
                    dwell += FIXED_DT;
                    if dwell >= DWELL_GRASP_SEC {
                        self.pending_dip_retract = None;
                        let target = Pose::new(retract_pos, top_down_orientation(retract_yaw));
                        if let Ok(t) = plan_lin(self.joints, target, self.speed_scale * 0.75, "dip_retract") {
                            self.set_trajectory(t);
                        }
                    } else {
                        self.pending_dip_retract = Some((retract_pos, retract_yaw, close, dwell));
                    }
                }
            }
            self.advance_standalone_fsm(traj_done);
        } else {
            // ROS 2 MoveIt 2 + ros2_control drives joints via `/joint_states`.
            self.refresh_kinematics();
            if self.last_safety.obstacle_collision {
                self.obstacle_collision_ticks = self.obstacle_collision_ticks.saturating_add(1);
            }
            self.sync_grasped_workpieces();
            self.update_hil_sensors();
        }
    }

    fn extract(&self, _state: &RuntimeState, frame: &mut RenderFrame) {
        let ros_to_ax = ros_to_axiom_mat();

        // When unfocused side-by-side with WSL2 terminal, Axiom pauses `step()` but still
        // renders `extract()`. Sample the live latest-joint mailbox so the 3D arm keeps moving
        // smoothly in real time without freezing and jumping on window focus return!
        let live_fk_owned = if self.backend == ControlBackend::Ros2MoveIt && self.ros.status().connected {
            self.ros
                .latest_joints()
                .map(|js| forward_kinematics(clamp_joints(js.joints)))
        } else {
            None
        };
        let render_fk = live_fk_owned.as_ref().unwrap_or(&self.fk);
        let render_tcp_pos = render_fk.tcp_pose().position;

        // 1. Render all 7 FANUC M-10iA links (STL PBR meshes if available, else procedural links).
        for i in 0..=NUM_JOINTS {
            let link_world = ros_to_ax * render_fk.links[i];
            if let Some(mesh) = &self.meshes.links[i] {
                frame.meshes.push(MeshFrame {
                    id: format!("fanuc_link_{i}"),
                    asset: mesh.asset.clone(),
                    vertices: mesh.vertices.clone(),
                    model: link_world,
                    material: None,
                    material_slots: None,
                    surface: Some(mesh.surface),
                    hidden: [0; 4],
                    style: None,
                    style_space: [Mat4::IDENTITY; 2],
                    cast_shadow: true,
                    static_geometry: true,
                    lightmap: None,
                });
            } else {
                // Stylized fallback link geometry if STL files are absent.
                let color = if i == 0 {
                    [0.24, 0.26, 0.29]
                } else if i == 6 {
                    [0.16, 0.18, 0.21]
                } else {
                    [0.95, 0.72, 0.08]
                };
                let scale = match i {
                    0 => Vec3::new(0.28, 0.28, 0.34),
                    1 => Vec3::new(0.22, 0.22, 0.24),
                    2 => Vec3::new(0.14, 0.14, 0.56),
                    3 => Vec3::new(0.15, 0.15, 0.22),
                    4 => Vec3::new(0.58, 0.11, 0.11),
                    5 => Vec3::new(0.12, 0.11, 0.11),
                    _ => Vec3::new(0.08, 0.09, 0.09),
                };
                let offset = match i {
                    0 => Vec3::new(0.0, 0.0, 0.17),
                    2 => Vec3::new(0.0, 0.0, 0.30),
                    4 => Vec3::new(0.32, 0.0, 0.0),
                    _ => Vec3::ZERO,
                };
                let m = link_world
                    * Mat4::from_translation(offset)
                    * Mat4::from_scale(scale);
                frame.instances.push(Instance::new(m, color, 0.0, false));
            }
        }

        // 2. Render 6-Axis F/T Sensor Collar + Custom Parallel-Jaw Gripper on `tool0` (+Z outward).
        let tool0_ax = ros_to_ax * render_fk.tool0;
        // Machined titanium 6-Axis F/T Sensor ring (ATI/Robotiq style) between flange and gripper
        let ft_ring = tool0_ax
            * Mat4::from_translation(Vec3::new(0.0, 0.0, 0.012))
            * Mat4::from_scale(Vec3::new(0.092, 0.092, 0.024));
        let ft_col = if self.sensors.wrench.overload_fault {
            [0.98, 0.20, 0.24]
        } else if self.sensors.wrench.contact_detected {
            [0.98, 0.72, 0.16]
        } else {
            [0.54, 0.60, 0.66]
        };
        frame.instances.push(Instance::new(
            ft_ring,
            ft_col,
            if self.sensors.wrench.contact_detected { 0.65 } else { 0.05 },
            false,
        ));
        // Adapter flange collar
        let collar = tool0_ax
            * Mat4::from_translation(Vec3::new(0.0, 0.0, 0.032))
            * Mat4::from_scale(Vec3::new(0.082, 0.082, 0.018));
        frame
            .instances
            .push(Instance::new(collar, [0.18, 0.20, 0.24], 0.0, false));
        // Pneumatic/electric actuator body
        let body = tool0_ax
            * Mat4::from_translation(Vec3::new(0.0, 0.0, 0.062))
            * Mat4::from_scale(Vec3::new(0.072, 0.125, 0.056));
        frame
            .instances
            .push(Instance::new(body, [0.26, 0.30, 0.35], 0.0, false));
        // Status LED ring on gripper housing (green=normal, amber=warn, red=fault/estop)
        let led_color = match self.last_safety.level {
            SafetyLevel::Normal => [0.18, 0.92, 0.65],
            SafetyLevel::Warning => [0.98, 0.72, 0.18],
            SafetyLevel::Fault | SafetyLevel::Estop => [0.98, 0.22, 0.26],
        };
        let led = tool0_ax
            * Mat4::from_translation(Vec3::new(0.0, 0.0, 0.042))
            * Mat4::from_scale(Vec3::new(0.080, 0.130, 0.010));
        frame
            .instances
            .push(Instance::new(led, led_color, 1.4, false));

        // Sliding left & right parallel jaws (gap scales with `gripper_opening`)
        let jaw_y = 0.022 + self.gripper_opening * 0.030;
        for sign in [-1.0_f32, 1.0_f32] {
            let finger = tool0_ax
                * Mat4::from_translation(Vec3::new(0.0, sign * jaw_y, 0.125))
                * Mat4::from_scale(Vec3::new(0.024, 0.014, 0.082));
            frame
                .instances
                .push(Instance::new(finger, [0.78, 0.82, 0.86], 0.0, false));
            let pad = tool0_ax
                * Mat4::from_translation(Vec3::new(0.0, sign * (jaw_y - 0.008), TCP_OFFSET_Z - 0.008))
                * Mat4::from_scale(Vec3::new(0.028, 0.007, 0.030));
            frame
                .instances
                .push(Instance::new(pad, [0.10, 0.11, 0.13], 0.0, false));
        }

        // 3. Render Industrial Workpieces (with live SE(2) yaw rotation + alignment stripe) & Pallet Slots.
        let render_tcp_yaw = tcp_planar_yaw(render_fk.tcp_pose().rotation);
        for wp in &self.workpieces {
            // If grasped while unfocused, keep the workpiece glued to the live rendered TCP!
            let (wp_pos, wp_yaw) = if wp.grasped {
                (render_tcp_pos + Vec3::new(0.0, 0.0, -0.010), render_tcp_yaw)
            } else {
                (wp.position_ros, wp.yaw_rad)
            };
            let wp_base = ros_to_ax * Mat4::from_translation(wp_pos) * Mat4::from_rotation_z(wp_yaw);
            // Workpiece solid cube
            let m = wp_base * Mat4::from_scale(Vec3::splat(WORKPIECE_SIZE_M));
            let em = if wp.grasped { 0.35 } else { 0.05 };
            frame.instances.push(Instance::new(m, wp.color, em, false));
            // Top orientation fiducial bar (shows exact workpiece yaw angle in 3D!)
            let fid = wp_base
                * Mat4::from_translation(Vec3::new(0.0, 0.0, WORKPIECE_HALF_H + 0.002))
                * Mat4::from_scale(Vec3::new(WORKPIECE_SIZE_M * 0.80, 0.010, 0.004));
            frame
                .instances
                .push(Instance::new(fid, [0.94, 0.97, 1.0], 0.35, false));

            // Glowing outbound slot marker
            let slot_m = ros_to_ax
                * Mat4::from_translation(Vec3::new(
                    wp.target_place_ros.x,
                    wp.target_place_ros.y,
                    TABLE_TOP_Z_ROS + 0.003,
                ))
                * Mat4::from_scale(Vec3::new(0.095, 0.095, 0.005));
            let slot_col = if wp.placed_at_outbound {
                [0.20, 0.90, 0.58]
            } else {
                [0.16, 0.42, 0.54]
            };
            frame
                .instances
                .push(Instance::new(slot_m, slot_col, 0.55, false));
        }

        // 4. Render Toggleable Center Obstacle Wall (synchronized with MoveIt 2 PlanningScene).
        if self.safety.obstacle_enabled {
            let center = OBSTACLE_WALL_BOX.center();
            let size = OBSTACLE_WALL_BOX.size();
            let wall_m = ros_to_ax * Mat4::from_translation(center) * Mat4::from_scale(size);
            let wall_col = if self.last_safety.obstacle_collision {
                [0.96, 0.18, 0.22]
            } else {
                [0.86, 0.48, 0.10]
            };
            let wall_em = if self.last_safety.obstacle_collision {
                1.2
            } else {
                0.22
            };
            frame
                .instances
                .push(Instance::new(wall_m, wall_col, wall_em, true));
            // Top hazard cap strip
            let cap_m = ros_to_ax
                * Mat4::from_translation(Vec3::new(center.x, center.y, OBSTACLE_WALL_BOX.max.z + 0.008))
                * Mat4::from_scale(Vec3::new(size.x + 0.01, size.y + 0.01, 0.016));
            frame
                .instances
                .push(Instance::new(cap_m, [0.98, 0.80, 0.12], 0.4, false));
        }

        // 4b. Render Physical HIL Sensor Hardware in the Workcell:
        // (a) Overhead RGB-D Vision Camera Gantry (mounted on rear edge of workbench)
        let gantry_bar_z = CAMERA_POS_ROS.z + 0.02;
        let pillar_h = (gantry_bar_z - TABLE_TOP_Z_ROS).max(0.4);
        let pillar_z = TABLE_TOP_Z_ROS + pillar_h * 0.5;
        for sign in [-1.0_f32, 1.0_f32] {
            let pillar = ros_to_ax
                * Mat4::from_translation(Vec3::new(1.13, sign * 0.65, pillar_z))
                * Mat4::from_scale(Vec3::new(0.042, 0.042, pillar_h));
            frame
                .instances
                .push(Instance::new(pillar, [0.22, 0.25, 0.29], 0.0, false));
        }
        let crossbar = ros_to_ax
            * Mat4::from_translation(Vec3::new(1.13, 0.0, gantry_bar_z))
            * Mat4::from_scale(Vec3::new(0.045, 1.34, 0.045));
        frame
            .instances
            .push(Instance::new(crossbar, [0.26, 0.29, 0.34], 0.0, false));
        let boom = ros_to_ax
            * Mat4::from_translation(Vec3::new(0.96, 0.0, gantry_bar_z))
            * Mat4::from_scale(Vec3::new(0.36, 0.042, 0.042));
        frame
            .instances
            .push(Instance::new(boom, [0.26, 0.29, 0.34], 0.0, false));
        // Stereo RGB-D camera pod (RealSense D435i form factor)
        let cam_pod = ros_to_ax
            * Mat4::from_translation(CAMERA_POS_ROS)
            * Mat4::from_scale(Vec3::new(0.055, 0.145, 0.042));
        frame
            .instances
            .push(Instance::new(cam_pod, [0.14, 0.16, 0.20], 0.0, false));
        let cam_led_col = if self.sensors.vision.online {
            [0.20, 0.88, 1.0]
        } else {
            [0.98, 0.22, 0.24]
        };
        let cam_led = ros_to_ax
            * Mat4::from_translation(CAMERA_POS_ROS + Vec3::new(0.0, 0.0, -0.023))
            * Mat4::from_scale(Vec3::new(0.026, 0.115, 0.008));
        frame
            .instances
            .push(Instance::new(cam_led, cam_led_col, 1.3, false));

        // (b) Industrial Safety Light Curtain Posts (yellow/black emitter & receiver)
        for post_base in [LIGHT_CURTAIN_POST_A_ROS, LIGHT_CURTAIN_POST_B_ROS] {
            let col_m = ros_to_ax
                * Mat4::from_translation(post_base + Vec3::new(0.0, 0.0, 0.58))
                * Mat4::from_scale(Vec3::new(0.052, 0.052, 1.16));
            let post_col = if self.sensors.plc.light_curtain_breached {
                [0.95, 0.20, 0.22]
            } else {
                [0.94, 0.72, 0.10]
            };
            frame
                .instances
                .push(Instance::new(col_m, post_col, 0.12, false));
            let cap_m = ros_to_ax
                * Mat4::from_translation(post_base + Vec3::new(0.0, 0.0, 1.18))
                * Mat4::from_scale(Vec3::new(0.058, 0.058, 0.045));
            let cap_col = if self.sensors.plc.light_curtain_breached {
                [1.0, 0.18, 0.22]
            } else {
                [0.18, 0.92, 0.58]
            };
            frame
                .instances
                .push(Instance::new(cap_m, cap_col, 1.4, false));
        }

        // (c) Optional Motorized Inbound Conveyor Belt (animated slats + encoder + tracking zone!)
        if self.conveyor.enabled {
            let belt_len = CONVEYOR_X_MAX - CONVEYOR_X_MIN;
            let belt_cx = (CONVEYOR_X_MIN + CONVEYOR_X_MAX) * 0.5;
            let belt_h = CONVEYOR_TOP_Z_ROS - TABLE_TOP_Z_ROS;
            // Belt rubber deck
            let deck = ros_to_ax
                * Mat4::from_translation(Vec3::new(
                    belt_cx,
                    CONVEYOR_Y_CENTER,
                    TABLE_TOP_Z_ROS + belt_h * 0.5,
                ))
                * Mat4::from_scale(Vec3::new(belt_len, CONVEYOR_Y_HALF_W * 2.0, belt_h));
            frame
                .instances
                .push(Instance::new(deck, [0.11, 0.13, 0.16], 0.0, false));
            // Brushed aluminum side guide rails
            for sign in [-1.0_f32, 1.0_f32] {
                let rail = ros_to_ax
                    * Mat4::from_translation(Vec3::new(
                        belt_cx,
                        CONVEYOR_Y_CENTER + sign * (CONVEYOR_Y_HALF_W + 0.010),
                        TABLE_TOP_Z_ROS + belt_h * 0.65,
                    ))
                    * Mat4::from_scale(Vec3::new(belt_len + 0.02, 0.018, belt_h * 1.35));
                frame
                    .instances
                    .push(Instance::new(rail, [0.46, 0.51, 0.56], 0.0, false));
            }
            // Animated moving transverse belt cleats driven by real rotary encoder displacement
            const NUM_SLATS: usize = 8;
            let pitch = belt_len / NUM_SLATS as f32;
            let phase = self.conveyor.encoder_pos_m.rem_euclid(pitch);
            for k in 0..NUM_SLATS {
                let sx = CONVEYOR_X_MIN + phase + k as f32 * pitch;
                if (CONVEYOR_X_MIN + 0.015..=CONVEYOR_X_MAX - 0.015).contains(&sx) {
                    let slat = ros_to_ax
                        * Mat4::from_translation(Vec3::new(
                            sx,
                            CONVEYOR_Y_CENTER,
                            CONVEYOR_TOP_Z_ROS + 0.0015,
                        ))
                        * Mat4::from_scale(Vec3::new(0.012, CONVEYOR_Y_HALF_W * 1.88, 0.003));
                    frame
                        .instances
                        .push(Instance::new(slat, [0.22, 0.27, 0.33], 0.06, false));
                }
            }
            // Downstream drive motor + incremental rotary encoder pod + status LED
            let enc_pos = Vec3::new(
                CONVEYOR_X_MAX - 0.02,
                CONVEYOR_Y_CENTER + CONVEYOR_Y_HALF_W + 0.048,
                TABLE_TOP_Z_ROS + 0.032,
            );
            let motor = ros_to_ax
                * Mat4::from_translation(enc_pos)
                * Mat4::from_scale(Vec3::new(0.075, 0.062, 0.058));
            frame
                .instances
                .push(Instance::new(motor, [0.18, 0.22, 0.26], 0.0, false));
            let enc_led_col = if self.safety.estop_latched {
                [1.0, 0.18, 0.22]
            } else if self.conveyor.running {
                [0.20, 0.94, 0.72]
            } else {
                [0.98, 0.74, 0.16]
            };
            let enc_led = ros_to_ax
                * Mat4::from_translation(enc_pos + Vec3::new(0.0, 0.0, 0.034))
                * Mat4::from_scale(Vec3::new(0.036, 0.026, 0.008));
            frame
                .instances
                .push(Instance::new(enc_led, enc_led_col, 1.4, false));

            // Dynamic Tracking Window lines on the belt edges
            if self.show_sensors_3d {
                let tz = CONVEYOR_TOP_Z_ROS + 0.005;
                let y0 = CONVEYOR_Y_CENTER - CONVEYOR_Y_HALF_W;
                let y1 = CONVEYOR_Y_CENTER + CONVEYOR_Y_HALF_W;
                let zcol = [0.22, 0.92, 1.0, 0.80];
                for x_line in [CONVEYOR_TRACK_X_MIN, CONVEYOR_TRACK_X_MAX] {
                    frame.debug_lines.push(DebugLine {
                        start: ros_point_to_axiom(Vec3::new(x_line, y0, tz)).to_array(),
                        end: ros_point_to_axiom(Vec3::new(x_line, y1, tz)).to_array(),
                        color: zcol,
                    });
                }
            }
        }

        // (d) 6 Photoelectric Presence Sensor LEDs (3 Inbound/Conveyor + 3 Outbound)
        let di_positions = if self.conveyor.enabled {
            let cz = CONVEYOR_TOP_Z_ROS + 0.010;
            [
                Vec3::new(0.53, CONVEYOR_Y_CENTER + CONVEYOR_Y_HALF_W + 0.010, cz),
                Vec3::new(0.76, CONVEYOR_Y_CENTER + CONVEYOR_Y_HALF_W + 0.010, cz),
                Vec3::new(0.99, CONVEYOR_Y_CENTER + CONVEYOR_Y_HALF_W + 0.010, cz),
                Vec3::new(0.66, -0.45, TABLE_TOP_Z_ROS + 0.006),
                Vec3::new(0.80, -0.45, TABLE_TOP_Z_ROS + 0.006),
                Vec3::new(0.94, -0.45, TABLE_TOP_Z_ROS + 0.006),
            ]
        } else {
            [
                Vec3::new(0.66, 0.45, TABLE_TOP_Z_ROS + 0.006),
                Vec3::new(0.80, 0.45, TABLE_TOP_Z_ROS + 0.006),
                Vec3::new(0.94, 0.45, TABLE_TOP_Z_ROS + 0.006),
                Vec3::new(0.66, -0.45, TABLE_TOP_Z_ROS + 0.006),
                Vec3::new(0.80, -0.45, TABLE_TOP_Z_ROS + 0.006),
                Vec3::new(0.94, -0.45, TABLE_TOP_Z_ROS + 0.006),
            ]
        };
        for (i, pos) in di_positions.iter().enumerate() {
            let active = self.sensors.plc.tray_presence_di[i];
            let led_m = ros_to_ax
                * Mat4::from_translation(*pos)
                * Mat4::from_scale(Vec3::new(0.022, 0.022, 0.010));
            let col = if active {
                [0.18, 0.95, 0.55]
            } else {
                [0.24, 0.28, 0.32]
            };
            frame
                .instances
                .push(Instance::new(led_m, col, if active { 1.3 } else { 0.0 }, false));
        }

        // 5. Debug 3D Overlays: Joint & TCP Coordinate Axes, Trajectory Arc, Safety Fence, HIL Sensors.
        if self.show_axes {
            push_frame_axes(&mut frame.debug_lines, ros_to_ax * render_fk.tcp, 0.14);
            for i in 1..=NUM_JOINTS {
                push_frame_axes(&mut frame.debug_lines, ros_to_ax * render_fk.links[i], 0.075);
            }
            if let Some(target) = self.last_target_pose {
                let target_ax = ros_to_ax * target.matrix();
                push_frame_axes(&mut frame.debug_lines, target_ax, 0.09);
                DebugLine::push_sphere(
                    &mut frame.debug_lines,
                    ros_point_to_axiom(target.position),
                    0.024,
                    [0.35, 0.95, 1.0, 0.9],
                );
            }
        }

        if self.show_fence {
            let a = ros_point_to_axiom(WORKSPACE_FENCE.min);
            let b = ros_point_to_axiom(WORKSPACE_FENCE.max);
            let fmin = a.min(b);
            let fmax = a.max(b);
            let col = if self.last_safety.fence_violation {
                [1.0, 0.2, 0.25, 0.95]
            } else {
                [0.22, 0.72, 0.85, 0.35]
            };
            DebugLine::push_aabb(&mut frame.debug_lines, fmin.to_array(), fmax.to_array(), col);
        }

        if self.show_trajectory {
            let pts: &[Vec3] = if self.backend == ControlBackend::Ros2MoveIt
                && self.ros_preview_points.len() >= 2
            {
                &self.ros_preview_points
            } else if let Some(traj) = &self.active_traj {
                &traj.tcp_preview
            } else {
                &[]
            };
            let traj_col = if self.backend == ControlBackend::Ros2MoveIt {
                [1.0, 0.72, 0.20, 0.95]
            } else {
                [0.28, 0.96, 0.82, 0.95]
            };
            for pair in pts.windows(2) {
                frame.debug_lines.push(DebugLine {
                    start: ros_point_to_axiom(pair[0]).to_array(),
                    end: ros_point_to_axiom(pair[1]).to_array(),
                    color: traj_col,
                });
            }
        }

        // 6. 3D HIL Sensor Visualizations: Light Curtain Laser Beams, RGB-D FOV Frustum,
        // Vision Estimated Bounding Boxes, and Live F/T Force Vector!
        if self.show_sensors_3d {
            // 6 horizontal safety light curtain laser beams
            let beam_col = if self.sensors.plc.light_curtain_breached {
                [1.0, 0.16, 0.22, 0.95]
            } else {
                [0.18, 0.92, 0.55, 0.42]
            };
            for k in 0..6 {
                let z = 0.24 + k as f32 * 0.17;
                let p_a = ros_point_to_axiom(LIGHT_CURTAIN_POST_A_ROS + Vec3::new(0.0, 0.0, z));
                let p_b = ros_point_to_axiom(LIGHT_CURTAIN_POST_B_ROS + Vec3::new(0.0, 0.0, z));
                frame.debug_lines.push(DebugLine {
                    start: p_a.to_array(),
                    end: p_b.to_array(),
                    color: beam_col,
                });
            }

            // Overhead RGB-D camera FOV frustum rays + detected workpiece bounding boxes
            if self.sensors.vision.online {
                let cam_ax = ros_point_to_axiom(CAMERA_POS_ROS);
                let corners = [
                    Vec3::new(TABLE_FOOTPRINT_MIN[0], TABLE_FOOTPRINT_MIN[1], TABLE_TOP_Z_ROS),
                    Vec3::new(TABLE_FOOTPRINT_MAX[0], TABLE_FOOTPRINT_MIN[1], TABLE_TOP_Z_ROS),
                    Vec3::new(TABLE_FOOTPRINT_MAX[0], TABLE_FOOTPRINT_MAX[1], TABLE_TOP_Z_ROS),
                    Vec3::new(TABLE_FOOTPRINT_MIN[0], TABLE_FOOTPRINT_MAX[1], TABLE_TOP_Z_ROS),
                ];
                let frustum_col = [0.25, 0.82, 1.0, 0.24];
                for c in corners {
                    frame.debug_lines.push(DebugLine {
                        start: cam_ax.to_array(),
                        end: ros_point_to_axiom(c).to_array(),
                        color: frustum_col,
                    });
                }
                for det in &self.sensors.vision.detections {
                    let half = Vec3::splat(WORKPIECE_HALF_H + 0.008);
                    let a = ros_point_to_axiom(det.estimated_pos_ros - half);
                    let b = ros_point_to_axiom(det.estimated_pos_ros + half);
                    let col = if det.occluded {
                        [0.98, 0.72, 0.18, 0.75]
                    } else {
                        [0.22, 0.92, 1.0, 0.85]
                    };
                    DebugLine::push_aabb(
                        &mut frame.debug_lines,
                        a.min(b).to_array(),
                        a.max(b).to_array(),
                        col,
                    );
                }
            }

            // Live 3D F/T Force vector from TCP when load/contact force exceeds 1.5 N
            let f_vec = Vec3::from_array(self.sensors.wrench.force_n);
            if f_vec.length() > 1.5 {
                let f_tip = render_tcp_pos + f_vec.clamp_length_max(30.0) * 0.012;
                let f_col = if self.sensors.wrench.overload_fault {
                    [1.0, 0.18, 0.22, 1.0]
                } else {
                    [1.0, 0.75, 0.20, 0.95]
                };
                frame.debug_lines.push(DebugLine {
                    start: ros_point_to_axiom(render_tcp_pos).to_array(),
                    end: ros_point_to_axiom(f_tip).to_array(),
                    color: f_col,
                });
            }
        }

        // 7. 3D Right-Click Target Reticle (Mint ring = accepted, Red ring + X = blocked by safety/IK)
        if let Some((pos_ros, accepted, ttl)) = self.click_marker {
            let alpha = (ttl / 1.5).clamp(0.25, 1.0);
            let col = if accepted {
                [0.24, 0.96, 0.78, alpha]
            } else {
                [1.0, 0.22, 0.28, alpha]
            };
            let radius = 0.048;
            const SEG: usize = 12;
            for i in 0..SEG {
                let a0 = (i as f32 / SEG as f32) * std::f32::consts::TAU;
                let a1 = ((i + 1) as f32 / SEG as f32) * std::f32::consts::TAU;
                let p0 = pos_ros + Vec3::new(a0.cos() * radius, a0.sin() * radius, 0.0);
                let p1 = pos_ros + Vec3::new(a1.cos() * radius, a1.sin() * radius, 0.0);
                frame.debug_lines.push(DebugLine {
                    start: ros_point_to_axiom(p0).to_array(),
                    end: ros_point_to_axiom(p1).to_array(),
                    color: col,
                });
            }
            if !accepted {
                let r2 = radius * 0.7;
                for (d0, d1) in [
                    (Vec3::new(-r2, -r2, 0.0), Vec3::new(r2, r2, 0.0)),
                    (Vec3::new(-r2, r2, 0.0), Vec3::new(r2, -r2, 0.0)),
                ] {
                    frame.debug_lines.push(DebugLine {
                        start: ros_point_to_axiom(pos_ros + d0).to_array(),
                        end: ros_point_to_axiom(pos_ros + d1).to_array(),
                        color: col,
                    });
                }
            }
        }
    }

    fn draw_ui(
        &self,
        ctx: &egui::Context,
        state: &RuntimeState,
        ui: &mut UiState,
    ) -> Option<Vec<Action>> {
        let mut actions = axiom_runtime::ui::draw_generic(ctx, state, ui);
        let ros_status = self.ros.status();
        let live_ros_js = if self.backend == ControlBackend::Ros2MoveIt && ros_status.connected {
            self.ros.latest_joints()
        } else {
            None
        };
        let live_joints = live_ros_js
            .as_ref()
            .map_or(self.joints, |js| clamp_joints(js.joints));
        let live_vels = live_ros_js
            .as_ref()
            .map_or(self.velocities, |js| js.velocities);
        let live_fk_owned = live_ros_js.map(|_| forward_kinematics(live_joints));
        let view_fk = live_fk_owned.as_ref().unwrap_or(&self.fk);
        let mut arm_links_ros = [Vec3::ZERO; NUM_JOINTS + 1];
        for (i, m) in view_fk.links.iter().enumerate() {
            arm_links_ros[i] = m.col(3).truncate();
        }
        let snap = HudSnapshot {
            joints: live_joints,
            velocities: live_vels,
            tcp_pose: view_fk.tcp_pose(),
            arm_links_ros,
            gripper_opening: self.gripper_opening,
            speed_scale: self.speed_scale,
            backend: self.backend,
            safety: &self.last_safety,
            obstacle_enabled: self.safety.obstacle_enabled,
            virtual_fence_enabled: self.safety.virtual_fence_enabled,
            show_axes: self.show_axes,
            show_fence: self.show_fence,
            show_trajectory: self.show_trajectory,
            show_sensors_3d: self.show_sensors_3d,
            job: &self.job,
            workpieces: &self.workpieces,
            conveyor: &self.conveyor,
            ros: &ros_status,
            manip_history: &self.manip_history,
            fz_history: &self.fz_history,
            sensors: &self.sensors,
            event_log: &self.event_log,
            stl_loaded: self.meshes.loaded_stl_count,
            last_ik_note: &self.last_ik_note,
            ros_launch_requested: self.ros_launch_requested,
        };
        if let Ok(mut view) = self.ui_view.lock() {
            draw_arm_hud(ctx, &snap, &mut view, &mut actions);
        }
        Some(actions)
    }

    fn metrics(&self) -> BTreeMap<String, Value> {
        BTreeMap::from([("arm".into(), self.inspect_snapshot())])
    }
}

impl ArmControllerSystem {
    fn inspect_snapshot(&self) -> Value {
        let tcp = self.fk.tcp_pose();
        let ros_status = self.ros.status();
        let placed_count = self
            .workpieces
            .iter()
            .filter(|w| w.placed_at_outbound)
            .count();
        json!({
            "backend": self.backend.as_str(),
            "joints_rad": self.joints,
            "tcp_pos_ros": tcp.position.to_array(),
            "tcp_rpy_rad": tcp.rpy(),
            "gripper_opening": self.gripper_opening,
            "manipulability": self.last_safety.manipulability,
            "safety_level": self.last_safety.level,
            "estop": self.last_safety.estop_latched,
            "obstacle_enabled": self.safety.obstacle_enabled,
            "obstacle_collision": self.last_safety.obstacle_collision,
            "obstacle_collision_ticks": self.obstacle_collision_ticks,
            "min_obstacle_clearance_m": self.last_safety.min_obstacle_clearance_m,
            "task_phase": self.job.phase,
            "completed_cycles": self.job.completed_cycles,
            "placed_workpieces": placed_count,
            "conveyor": {
                "enabled": self.conveyor.enabled,
                "running": self.sensors.conveyor.running,
                "speed_mps": self.sensors.conveyor.speed_mps,
                "encoder_pos_m": self.conveyor.encoder_pos_m,
                "encoder_ticks": self.sensors.conveyor.encoder_ticks,
            },
            "stl_loaded": self.meshes.loaded_stl_count,
            "ros2_connected": ros_status.connected,
            "moveit_ready": ros_status.moveit_ready,
            "sensors": {
                "vision_online": self.sensors.vision.online,
                "vision_detections": self.sensors.vision.detections.len(),
                "depth_obstacle": self.sensors.vision.depth_obstacle_detected,
                "gripper_stroke_mm": self.sensors.gripper.stroke_mm,
                "gripper_current_amp": self.sensors.gripper.current_amp,
                "grasp_status": self.sensors.gripper.status,
                "ft_force_n": self.sensors.wrench.force_n,
                "ft_overload": self.sensors.wrench.overload_fault,
                "light_curtain_breached": self.sensors.plc.light_curtain_breached,
                "sto_active": self.sensors.plc.sto_active,
                "tray_presence_di": self.sensors.plc.tray_presence_di,
            },
        })
    }
}

fn parse_task_phase(s: &str) -> TaskPhase {
    match s {
        "move_pre_pick" => TaskPhase::MovePrePick,
        "descend_pick" => TaskPhase::DescendPick,
        "grasp_close" => TaskPhase::GraspClose,
        "lift_pick" => TaskPhase::LiftPick,
        "transit" => TaskPhase::Transit,
        "descend_place" => TaskPhase::DescendPlace,
        "release_open" => TaskPhase::ReleaseOpen,
        "lift_place" => TaskPhase::LiftPlace,
        "return_ready" => TaskPhase::ReturnReady,
        "fault" => TaskPhase::Fault,
        _ => TaskPhase::Idle,
    }
}

fn spawn_wsl_ros2_terminal() -> bool {
    #[cfg(windows)]
    {
        let mut candidates = vec![std::path::PathBuf::from("Start ROS2 Stack.cmd")];
        if let Ok(exe) = std::env::current_exe() {
            if let Some(root) = exe.parent().and_then(|p| p.parent()).and_then(|p| p.parent()) {
                candidates.push(root.join("Start ROS2 Stack.cmd"));
            }
        }
        let cmd_path = candidates.into_iter().find(|p| p.is_file());
        if let Some(path) = cmd_path {
            return std::process::Command::new("cmd")
                .args([
                    "/C",
                    "start",
                    "Axiom Arm Cell - WSL2 ROS 2 Humble",
                    "cmd",
                    "/K",
                    &path.to_string_lossy(),
                ])
                .spawn()
                .is_ok();
        }
        std::process::Command::new("cmd")
            .args([
                "/C",
                "start",
                "Axiom Arm Cell - WSL2 ROS 2 Humble",
                "wsl",
                "-e",
                "bash",
                "-c",
                "bash ./ros2_ws/start_arm_cell.sh",
            ])
            .spawn()
            .is_ok()
    }
    #[cfg(not(windows))]
    {
        false
    }
}

fn push_frame_axes(out: &mut Vec<DebugLine>, m: Mat4, len: f32) {
    let o = m.col(3).truncate();
    let x = o + m.col(0).truncate().normalize_or(Vec3::X) * len;
    let y = o + m.col(1).truncate().normalize_or(Vec3::Y) * len;
    let z = o + m.col(2).truncate().normalize_or(Vec3::Z) * len;
    out.push(DebugLine {
        start: o.to_array(),
        end: x.to_array(),
        color: [0.98, 0.25, 0.25, 0.95],
    });
    out.push(DebugLine {
        start: o.to_array(),
        end: y.to_array(),
        color: [0.25, 0.95, 0.35, 0.95],
    });
    out.push(DebugLine {
        start: o.to_array(),
        end: z.to_array(),
        color: [0.25, 0.55, 1.0, 0.95],
    });
}
