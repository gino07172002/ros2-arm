//! Industrial Virtual Teach Pendant, Real-Time Telemetry Panel, Manipulability Chart,
//! and Interactive Build-vs-Buy Architecture Inspector built with `egui`.
//!
//! **Industry classification: IN-HOUSE CUSTOM HMI**
//! Factory cells never expose RViz2 to line operators. Companies build dedicated Teach
//! Pendants / SCADA HMIs with safety interlocks, task workflows, and real-time diagnostics.

use crate::ros_bridge::RosBridgeStatus;
use crate::workcell::{ConveyorState, EventEntry, EventSeverity, PickPlaceJob, TaskPhase, Workpiece};
use arm_kinematics::{
    project_base_to_pixel, GraspStatus, Pose, SafetyLevel, SafetyReport, SensorSuiteState,
    CAMERA_POS_ROS, CAM_CX, CAM_CY, CAM_FX, CAM_FY, CAM_HEIGHT, CAM_WIDTH, CONVEYOR_TOP_Z_ROS,
    CONVEYOR_TRACK_X_MAX, CONVEYOR_TRACK_X_MIN, CONVEYOR_X_MAX, CONVEYOR_X_MIN, CONVEYOR_Y_CENTER,
    CONVEYOR_Y_HALF_W, FANUC_M10IA_JOINTS, NUM_JOINTS, OBSTACLE_WALL_BOX, TABLE_FOOTPRINT_MAX,
    TABLE_FOOTPRINT_MIN, TABLE_TOP_Z_ROS,
};
use axiom_core::gameplay::RuntimeCommand;
use axiom_runtime::ui::Action;
use egui::{Align2, Color32, RichText, Stroke, Vec2};
use serde_json::json;
use std::collections::VecDeque;

const C_MINT: Color32 = Color32::from_rgb(92, 240, 198);
const C_AMBER: Color32 = Color32::from_rgb(248, 190, 68);
const C_RED: Color32 = Color32::from_rgb(245, 76, 86);
const C_CYAN: Color32 = Color32::from_rgb(80, 200, 255);
const C_MUTED: Color32 = Color32::from_rgb(154, 174, 178);
const C_PANEL_BG: Color32 = Color32::from_rgba_premultiplied(11, 18, 24, 232);
const C_CARD_BG: Color32 = Color32::from_rgb(20, 32, 40);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PendantTab {
    TaskFsm,
    JointJog,
    CartesianIk,
    SensorsHil,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControlBackend {
    StandaloneRust,
    Ros2MoveIt,
}

impl ControlBackend {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::StandaloneRust => "standalone",
            Self::Ros2MoveIt => "ros2",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CameraViewMode {
    Rgb,
    Depth,
    Mask,
}

/// Purely visual/presentation state owned by the UI layer (never alters simulation directly).
pub struct UiViewState {
    pub tab: PendantTab,
    pub show_architecture_modal: bool,
    pub show_camera_pip: bool,
    pub camera_mode: CameraViewMode,
    pub camera_inspect_wp: usize,
    pub planner_choice: String,
    pub cart_target_pos: [f32; 3],
    pub cart_target_yaw_deg: f32,
    pub cart_synced_once: bool,
    pub ros_jog_draft: Option<[f32; NUM_JOINTS]>,
}

impl Default for UiViewState {
    fn default() -> Self {
        Self {
            tab: PendantTab::TaskFsm,
            show_architecture_modal: false,
            show_camera_pip: true,
            camera_mode: CameraViewMode::Rgb,
            camera_inspect_wp: 0,
            planner_choice: "OMPL".into(),
            cart_target_pos: [0.76, 0.0, 0.68],
            cart_target_yaw_deg: 0.0,
            cart_synced_once: false,
            ros_jog_draft: None,
        }
    }
}

/// Read-only snapshot passed from `ArmControllerSystem` to the HMI renderer.
pub struct HudSnapshot<'a> {
    pub joints: [f32; NUM_JOINTS],
    pub velocities: [f32; NUM_JOINTS],
    pub tcp_pose: Pose,
    pub arm_links_ros: [glam::Vec3; NUM_JOINTS + 1],
    pub gripper_opening: f32,
    pub speed_scale: f32,
    pub backend: ControlBackend,
    pub safety: &'a SafetyReport,
    pub obstacle_enabled: bool,
    pub virtual_fence_enabled: bool,
    pub show_axes: bool,
    pub show_fence: bool,
    pub show_trajectory: bool,
    pub show_sensors_3d: bool,
    pub job: &'a PickPlaceJob,
    pub workpieces: &'a [Workpiece],
    pub conveyor: &'a ConveyorState,
    pub ros: &'a RosBridgeStatus,
    pub manip_history: &'a VecDeque<f32>,
    pub fz_history: &'a VecDeque<f32>,
    pub sensors: &'a SensorSuiteState,
    pub event_log: &'a VecDeque<EventEntry>,
    pub stl_loaded: usize,
    pub last_ik_note: &'a str,
    pub ros_launch_requested: bool,
}

fn arm_call(action: &str, args: serde_json::Value) -> Action {
    Action::Gameplay(RuntimeCommand::Call {
        capability: "arm".into(),
        action: action.into(),
        args,
    })
}

fn reset_camera_action() -> Action {
    Action::Gameplay(RuntimeCommand::Call {
        capability: "camera".into(),
        action: "follow.set".into(),
        args: json!({
            "id": "camera/orbit",
            "distance": 2.68,
            "yaw": 62.0,
            "pitch": 29.0,
        }),
    })
}

pub fn draw_arm_hud(
    ctx: &egui::Context,
    snap: &HudSnapshot<'_>,
    view: &mut UiViewState,
    actions: &mut Vec<Action>,
) {
    if !view.cart_synced_once {
        view.cart_target_pos = snap.tcp_pose.position.to_array();
        view.cart_synced_once = true;
    }

    draw_left_pendant(ctx, snap, view, actions);
    draw_right_telemetry(ctx, snap, view, actions);
    draw_bottom_hint_bar(ctx, snap);

    if view.show_architecture_modal {
        draw_architecture_inspector(ctx, snap, view);
    }
}

fn draw_left_pendant(
    ctx: &egui::Context,
    snap: &HudSnapshot<'_>,
    view: &mut UiViewState,
    actions: &mut Vec<Action>,
) {
    egui::SidePanel::left("arm_teach_pendant")
        .resizable(false)
        .exact_width(314.0)
        .frame(
            egui::Frame::side_top_panel(&ctx.style())
                .fill(C_PANEL_BG)
                .inner_margin(egui::Margin::same(10)),
        )
        .show(ctx, |ui| {
            ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);

            // Header badge
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("AXIOM ARM CELL")
                        .strong()
                        .size(15.0)
                        .color(C_MINT),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let mesh_tag = if snap.stl_loaded == 7 {
                        "FANUC M-10iA STL"
                    } else {
                        "FANUC M-10iA"
                    };
                    ui.label(RichText::new(mesh_tag).monospace().size(10.5).color(C_AMBER));
                });
            });
            ui.label(
                RichText::new("虛擬示教器 Virtual Teach Pendant · 6-DOF")
                    .size(11.0)
                    .color(C_MUTED),
            );
            ui.separator();

            // 1. E-STOP INTERLOCK BAR (Safety-critical, always visible at top)
            ui.horizontal(|ui| {
                if snap.safety.estop_latched {
                    let reset_btn = egui::Button::new(
                        RichText::new("↺ 解除急停 RESET E-STOP")
                            .strong()
                            .color(Color32::BLACK),
                    )
                    .fill(C_AMBER)
                    .min_size(Vec2::new(292.0, 30.0));
                    if ui.add(reset_btn).clicked() {
                        actions.push(arm_call("estop", json!({"active": false})));
                    }
                } else {
                    let estop_btn = egui::Button::new(
                        RichText::new("⛔ 緊急停止 E-STOP (Cat-1)")
                            .strong()
                            .color(Color32::WHITE),
                    )
                    .fill(Color32::from_rgb(190, 36, 46))
                    .min_size(Vec2::new(292.0, 30.0));
                    if ui.add(estop_btn).clicked() {
                        actions.push(arm_call(
                            "estop",
                            json!({"active": true, "reason": "Operator Teach Pendant E-Stop"}),
                        ));
                    }
                }
            });

            // 2. Backend & ROS 2 MoveIt 2 connection card
            egui::Frame::new()
                .fill(C_CARD_BG)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::same(8))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new("控制後端 Backend (雙模式熱切換)")
                            .size(11.0)
                            .color(C_MUTED),
                    );
                    ui.horizontal(|ui| {
                        let rust_sel = snap.backend == ControlBackend::StandaloneRust;
                        if ui
                            .selectable_label(rust_sel, "Rust 自研 120Hz")
                            .clicked()
                            && !rust_sel
                        {
                            actions.push(arm_call("set_backend", json!({"backend": "standalone"})));
                        }
                        let ros_sel = snap.backend == ControlBackend::Ros2MoveIt;
                        if ui
                            .selectable_label(ros_sel, "ROS 2 + MoveIt 2 (WSL2)")
                            .clicked()
                            && !ros_sel
                        {
                            actions.push(arm_call("set_backend", json!({"backend": "ros2"})));
                        }
                    });

                    ui.horizontal(|ui| {
                        let (dot_color, label) = if snap.ros.connected {
                            if snap.ros.moveit_ready {
                                (C_MINT, "● MoveIt 2 + ros2_control 就緒")
                            } else {
                                (C_AMBER, "● ROS 2 Bridge 已連線 (MoveIt 初始化中)")
                            }
                        } else if snap.ros_launch_requested {
                            (C_AMBER, "⏳ 正在啟動 WSL2 ROS 2（約需 20~40 秒）...")
                        } else {
                            (C_MUTED, "○ WSL2 ROS 2 未啟動 (目前離線)")
                        };
                        ui.label(RichText::new(label).size(11.0).color(dot_color));
                    });

                    if snap.backend == ControlBackend::Ros2MoveIt && !snap.ros.moveit_ready {
                        let warn_txt = if snap.ros.connected {
                            "⏳ MoveIt 2 正在載入規劃器，綠燈亮起後即可控制。"
                        } else if snap.ros_launch_requested {
                            "⏳ 已開啟 WSL2 終端視窗啟動 MoveIt 2，請稍候自動連線..."
                        } else {
                            "⚠ 尚未啟動 WSL2 ROS 2！請按下方「啟動 WSL2 ROS 2」按鈕，或切回 Rust 自研 120Hz。"
                        };
                        ui.label(RichText::new(warn_txt).size(10.5).color(C_AMBER));
                    }

                    ui.horizontal(|ui| {
                        if snap.ros.connected {
                            if ui.small_button("斷開 ROS 2").clicked() {
                                actions.push(arm_call("ros_connect", json!({"connect": false})));
                            }
                        } else {
                            if ui
                                .add(
                                    egui::Button::new(
                                        RichText::new("▶ 啟動 WSL2 ROS 2")
                                            .strong()
                                            .color(Color32::BLACK),
                                    )
                                    .fill(C_MINT),
                                )
                                .clicked()
                            {
                                actions.push(arm_call("launch_ros2", json!({})));
                            }
                            if ui.small_button("重連 9100").clicked() {
                                actions.push(arm_call("ros_connect", json!({"connect": true})));
                            }
                        }
                        ui.label(
                            RichText::new(format!("RX:{} TX:{}", snap.ros.rx_messages, snap.ros.tx_messages))
                                .monospace()
                                .size(10.0)
                                .color(C_MUTED),
                        );
                    });
                });

            // 3. Global cell controls: speed + obstacle wall toggle
            egui::Frame::new()
                .fill(C_CARD_BG)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::same(8))
                .show(ui, |ui| {
                    let mut speed_pct = (snap.speed_scale * 100.0).round();
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("速度倍率 Speed").size(11.5));
                        if ui
                            .add(
                                egui::Slider::new(&mut speed_pct, 15.0..=100.0)
                                    .suffix("%")
                                    .fixed_decimals(0),
                            )
                            .changed()
                        {
                            actions.push(arm_call(
                                "set_speed",
                                json!({"speed": (speed_pct / 100.0) as f64}),
                            ));
                        }
                    });

                    ui.horizontal(|ui| {
                        ui.label(RichText::new("入料模式:").size(11.0).color(C_MUTED));
                        let static_sel = !snap.conveyor.enabled;
                        if ui.selectable_label(static_sel, "靜態料盤").clicked() && !static_sel {
                            actions.push(arm_call("set_conveyor", json!({"enabled": false})));
                        }
                        let conv_sel = snap.conveyor.enabled;
                        if ui
                            .selectable_label(conv_sel, "移動輸送帶 (動態追蹤)")
                            .clicked()
                            && !conv_sel
                        {
                            actions.push(arm_call("set_conveyor", json!({"enabled": true})));
                        }
                    });

                    if snap.conveyor.enabled {
                        let mut belt_mm_s = (snap.conveyor.speed_mps * 1000.0).round();
                        ui.horizontal(|ui| {
                            let run_lbl = if snap.conveyor.running { "⏹ 暫停" } else { "▶ 啟動" };
                            if ui.small_button(run_lbl).clicked() {
                                actions.push(arm_call(
                                    "set_conveyor",
                                    json!({"running": !snap.conveyor.running}),
                                ));
                            }
                            ui.label(RichText::new("帶速").size(10.5).color(C_CYAN));
                            if ui
                                .add(
                                    egui::Slider::new(&mut belt_mm_s, 20.0..=120.0)
                                        .suffix(" mm/s")
                                        .fixed_decimals(0),
                                )
                                .changed()
                            {
                                actions.push(arm_call(
                                    "set_conveyor",
                                    json!({"speed_mps": (belt_mm_s / 1000.0) as f64}),
                                ));
                            }
                        });
                    }

                    ui.horizontal(|ui| {
                        let mut obs = snap.obstacle_enabled;
                        if ui
                            .checkbox(&mut obs, "中間障礙物隔板 (測試避障規劃)")
                            .changed()
                        {
                            actions.push(arm_call("set_obstacle", json!({"enabled": obs})));
                        }
                    });

                    ui.horizontal(|ui| {
                        ui.label(RichText::new("規劃器 Planner:").size(11.0).color(C_MUTED));
                        for p in ["OMPL", "PILZ_PTP", "PILZ_LIN"] {
                            if ui.selectable_label(view.planner_choice == p, p).clicked() {
                                view.planner_choice = p.to_string();
                            }
                        }
                    });
                });

            // 3b. Always-visible Quick Gripper Bar (works directly during right-click Free Move!)
            egui::Frame::new()
                .fill(C_CARD_BG)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::same(8))
                .show(ui, |ui| {
                    let held = snap.workpieces.iter().find(|w| w.grasped);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("夾爪 Gripper ({:.0}%)", snap.gripper_opening * 100.0))
                                .size(11.0)
                                .color(C_MUTED),
                        );
                        if let Some(wp) = held {
                            ui.label(
                                RichText::new(format!("● 夾持 {}", wp.label))
                                    .strong()
                                    .size(11.0)
                                    .color(C_MINT),
                            );
                        }
                    });
                    ui.horizontal(|ui| {
                        if ui.small_button("張開 Open (G)").clicked() {
                            actions.push(arm_call("set_gripper", json!({"opening": 1.0})));
                        }
                        if ui.small_button("夾緊 Close (G)").clicked() {
                            actions.push(arm_call("set_gripper", json!({"opening": 0.0})));
                        }
                        let dip_lbl = if held.is_some() {
                            "⬇ 下降放置"
                        } else {
                            "⬇ 下降夾取"
                        };
                        if ui
                            .add_enabled(
                                !snap.safety.estop_latched,
                                egui::Button::new(RichText::new(dip_lbl).strong().color(Color32::BLACK))
                                    .fill(C_CYAN)
                                    .small(),
                            )
                            .clicked()
                        {
                            actions.push(arm_call("dip_grip", json!({})));
                        }
                    });
                });

            // 4. Mode Tabs
            ui.horizontal(|ui| {
                ui.selectable_value(&mut view.tab, PendantTab::TaskFsm, "任務 FSM");
                ui.selectable_value(&mut view.tab, PendantTab::JointJog, "關節示教");
                ui.selectable_value(&mut view.tab, PendantTab::CartesianIk, "笛卡爾 IK");
                ui.selectable_value(&mut view.tab, PendantTab::SensorsHil, "感測器 HIL");
            });
            ui.separator();

            egui::ScrollArea::vertical().show(ui, |ui| match view.tab {
                PendantTab::TaskFsm => draw_tab_task_fsm(ui, snap, actions),
                PendantTab::JointJog => draw_tab_joint_jog(ui, snap, view, actions),
                PendantTab::CartesianIk => draw_tab_cartesian_ik(ui, snap, view, actions),
                PendantTab::SensorsHil => draw_tab_sensors_hil(ui, snap, actions),
            });
        });
}

fn draw_tab_task_fsm(ui: &mut egui::Ui, snap: &HudSnapshot<'_>, actions: &mut Vec<Action>) {
    egui::Frame::new()
        .fill(C_CARD_BG)
        .corner_radius(6.0)
        .inner_margin(egui::Margin::same(8))
        .show(ui, |ui| {
            ui.label(
                RichText::new("Pick-and-Place 狀態機 (自研任務編排層)")
                    .strong()
                    .size(11.5)
                    .color(C_CYAN),
            );
            let phase_color = match snap.job.phase {
                TaskPhase::Idle => C_MUTED,
                TaskPhase::Fault => C_RED,
                _ => C_MINT,
            };
            ui.label(RichText::new(snap.job.phase.label()).strong().size(11.0).color(phase_color));
            ui.add(
                egui::ProgressBar::new(snap.job.phase.progress())
                    .desired_height(8.0)
                    .fill(C_MINT),
            );
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("完成循環: {}", snap.job.completed_cycles))
                        .size(11.0),
                );
                let placed = snap.workpieces.iter().filter(|w| w.placed_at_outbound).count();
                ui.label(
                    RichText::new(format!("出料盤: {placed}/{}", snap.workpieces.len()))
                        .size(11.0)
                        .color(C_MUTED),
                );
            });
            if let Some(last_s) = snap.job.last_cycle_time_sec {
                let avg_s = snap.job.avg_cycle_time_sec().unwrap_or(last_s);
                ui.label(
                    RichText::new(format!("產線節拍 Cycle Time: {last_s:.1}s · 平均 {avg_s:.1}s/件"))
                        .size(10.2)
                        .color(C_MINT),
                );
            } else if snap.job.cycle_elapsed_sec > 0.05 {
                ui.label(
                    RichText::new(format!("本次節拍計時: {:.1}s", snap.job.cycle_elapsed_sec))
                        .size(10.2)
                        .color(C_CYAN),
                );
            }
            if !snap.job.last_note.is_empty() {
                ui.label(RichText::new(&snap.job.last_note).size(10.5).color(C_MUTED));
            }
        });

    ui.add_space(4.0);
    let busy = snap.job.phase != TaskPhase::Idle && snap.job.phase != TaskPhase::Fault;
    ui.horizontal(|ui| {
        if ui
            .add_enabled(
                !busy && !snap.safety.estop_latched,
                egui::Button::new("▶ 單件搬運 Pick&Place").min_size(Vec2::new(142.0, 28.0)),
            )
            .clicked()
        {
            actions.push(arm_call(
                "run_task",
                json!({"mode": "single", "continuous": false}),
            ));
        }
        if ui
            .add_enabled(
                !busy && !snap.safety.estop_latched,
                egui::Button::new("🔁 連續自動循環").min_size(Vec2::new(138.0, 28.0)),
            )
            .clicked()
        {
            actions.push(arm_call(
                "run_task",
                json!({"mode": "continuous", "continuous": true}),
            ));
        }
    });

    ui.horizontal(|ui| {
        if ui
            .add_enabled(busy, egui::Button::new("⏹ 停止任務").min_size(Vec2::new(92.0, 24.0)))
            .clicked()
        {
            actions.push(arm_call("run_task", json!({"mode": "stop"})));
        }
        if ui
            .add(egui::Button::new("🏠 回 Ready").min_size(Vec2::new(92.0, 24.0)))
            .clicked()
        {
            actions.push(arm_call("home", json!({"pose": "ready"})));
        }
        if ui
            .add(egui::Button::new("↺ 重置工件").min_size(Vec2::new(92.0, 24.0)))
            .clicked()
        {
            actions.push(arm_call("reset_workpieces", json!({})));
        }
    });

    if ui
        .add_enabled(
            !snap.safety.estop_latched,
            egui::Button::new(
                RichText::new("★ 隨機偏移旋轉工件 (測試視覺引導抓取)")
                    .strong()
                    .color(Color32::BLACK),
            )
            .fill(C_AMBER)
            .min_size(Vec2::new(288.0, 25.0)),
        )
        .clicked()
    {
        actions.push(arm_call("randomize_workpieces", json!({})));
    }

    ui.add_space(6.0);
    ui.label(RichText::new("快速姿態點位 Quick Presets").size(11.0).color(C_MUTED));
    ui.horizontal_wrapped(|ui| {
        for (label, pose_id) in [
            ("Ready 待命", "ready"),
            ("Home 收納", "home"),
            ("Zero 原點", "zero"),
            ("Pick 上方", "pick_pre"),
            ("Place 上方", "place_pre"),
        ] {
            if ui.small_button(label).clicked() {
                actions.push(arm_call("home", json!({"pose": pose_id})));
            }
        }
    });

    ui.add_space(6.0);
    ui.label(RichText::new("工件狀態 Workpieces").size(11.0).color(C_MUTED));
    for wp in snap.workpieces {
        ui.horizontal(|ui| {
            let c = Color32::from_rgb(
                (wp.color[0] * 255.0) as u8,
                (wp.color[1] * 255.0) as u8,
                (wp.color[2] * 255.0) as u8,
            );
            ui.label(RichText::new("■").color(c));
            ui.label(RichText::new(&wp.label).monospace().size(11.0));
            let st = if wp.grasped {
                "夾持中 GRASPED"
            } else if wp.placed_at_outbound {
                "出料盤 Outbound"
            } else {
                "入料盤 Inbound"
            };
            ui.label(RichText::new(st).size(10.5).color(C_MUTED));
            if wp.yaw_rad.abs() > 0.02 {
                ui.label(
                    RichText::new(format!("{:+.0}°", wp.yaw_rad.to_degrees()))
                        .monospace()
                        .size(10.0)
                        .color(C_AMBER),
                );
            }
        });
    }

    // Compact Timestamped Event Log (Industry SCADA/HMI Traceability)
    ui.add_space(6.0);
    egui::Frame::new()
        .fill(C_CARD_BG)
        .corner_radius(5.0)
        .inner_margin(egui::Margin::same(6))
        .show(ui, |ui| {
            ui.spacing_mut().item_spacing = Vec2::new(3.0, 2.0);
            ui.label(RichText::new("系統事件日誌 Event Log").strong().size(10.5).color(C_CYAN));
            for ev in snap.event_log.iter().rev().take(6) {
                let col = match ev.severity {
                    EventSeverity::Info => Color32::from_rgb(190, 224, 222),
                    EventSeverity::Warn => C_AMBER,
                    EventSeverity::Fault => C_RED,
                };
                let mins = (ev.sim_sec / 60.0).floor() as u32;
                let secs = ev.sim_sec % 60.0;
                ui.label(
                    RichText::new(format!(
                        "[{mins:02}:{secs:04.1}] [{}] {}",
                        ev.tag, ev.message
                    ))
                    .size(9.5)
                    .color(col),
                );
            }
        });
}

fn draw_tab_joint_jog(
    ui: &mut egui::Ui,
    snap: &HudSnapshot<'_>,
    view: &mut UiViewState,
    actions: &mut Vec<Action>,
) {
    let is_ros = snap.backend == ControlBackend::Ros2MoveIt;
    let hint = if is_ros {
        "ROS 2 模式：拖曳滑桿後「放開滑鼠」再由 MoveIt 2 規劃執行"
    } else {
        "各軸關節角示教 (單位: deg · URDF 硬限位保護)"
    };
    ui.label(RichText::new(hint).size(11.0).color(C_MUTED));

    let mut updated = if is_ros {
        view.ros_jog_draft.unwrap_or(snap.joints)
    } else {
        view.ros_jog_draft = None;
        snap.joints
    };
    let mut changed = false;
    let mut commit_ros = false;

    for (i, spec) in FANUC_M10IA_JOINTS.iter().enumerate() {
        let mut deg = updated[i].to_degrees();
        let lo = spec.lower.to_degrees();
        let hi = spec.upper.to_degrees();
        let warn = snap.safety.soft_limit_joints[i];

        ui.horizontal(|ui| {
            let lbl_color = if warn { C_AMBER } else { Color32::WHITE };
            ui.label(
                RichText::new(format!("J{}", i + 1))
                    .monospace()
                    .strong()
                    .color(lbl_color),
            );
            let resp = ui.add(
                egui::Slider::new(&mut deg, lo..=hi)
                    .suffix("°")
                    .fixed_decimals(1),
            );
            if resp.changed() {
                updated[i] = deg.to_radians();
                changed = true;
            }
            if is_ros && (resp.drag_stopped() || (resp.lost_focus() && changed)) {
                commit_ros = true;
            }
        });
    }
    if is_ros {
        if changed {
            view.ros_jog_draft = Some(updated);
        }
        if commit_ros {
            let target = view.ros_jog_draft.take().unwrap_or(updated);
            actions.push(arm_call("set_joints", json!({"joints": target, "direct": false})));
        }
    } else if changed {
        actions.push(arm_call("set_joints", json!({"joints": updated, "direct": true})));
    }
    if !snap.last_ik_note.is_empty() {
        ui.label(RichText::new(snap.last_ik_note).size(10.2).color(C_AMBER));
    }

    ui.separator();
    ui.label(RichText::new("平行電爪 Parallel Gripper").size(11.5));
    let mut open_pct = (snap.gripper_opening * 100.0).round();
    if ui
        .add(egui::Slider::new(&mut open_pct, 0.0..=100.0).suffix("%"))
        .changed()
    {
        actions.push(arm_call(
            "set_gripper",
            json!({"opening": (open_pct / 100.0) as f64}),
        ));
    }
    ui.horizontal(|ui| {
        if ui.button("張開 Open (100%)").clicked() {
            actions.push(arm_call("set_gripper", json!({"opening": 1.0})));
        }
        if ui.button("夾緊 Close (0%)").clicked() {
            actions.push(arm_call("set_gripper", json!({"opening": 0.0})));
        }
    });
}

fn draw_tab_cartesian_ik(
    ui: &mut egui::Ui,
    snap: &HudSnapshot<'_>,
    view: &mut UiViewState,
    actions: &mut Vec<Action>,
) {
    ui.label(
        RichText::new("笛卡爾目標位姿 (ROS base_link Z-up · 單位 mm)")
            .size(11.0)
            .color(C_MUTED),
    );
    ui.horizontal(|ui| {
        if ui.small_button("同步目前 TCP").clicked() {
            view.cart_target_pos = snap.tcp_pose.position.to_array();
            view.cart_target_yaw_deg = snap.tcp_pose.rpy()[2].to_degrees();
        }
        ui.label(RichText::new("右鍵點擊 3D 工作台可直接指定").size(10.0).color(C_CYAN));
    });

    let ranges = [
        ("X (前後)", 0, 420.0..=1180.0),
        ("Y (左右)", 1, -680.0..=680.0),
        ("Z (高度)", 2, 445.0..=1450.0),
    ];
    for (lbl, idx, range) in ranges {
        let mut mm = view.cart_target_pos[idx] * 1000.0;
        ui.horizontal(|ui| {
            ui.label(RichText::new(lbl).size(11.0));
            if ui
                .add(egui::Slider::new(&mut mm, range).suffix(" mm").fixed_decimals(0))
                .changed()
            {
                view.cart_target_pos[idx] = mm / 1000.0;
            }
        });
    }
    ui.horizontal(|ui| {
        ui.label(RichText::new("Yaw 旋轉").size(11.0));
        ui.add(
            egui::Slider::new(&mut view.cart_target_yaw_deg, -180.0..=180.0)
                .suffix("°")
                .fixed_decimals(0),
        );
    });

    ui.add_space(4.0);
    let mode_str = if view.planner_choice == "PILZ_LIN" {
        "LIN"
    } else if view.planner_choice == "OMPL" {
        "OMPL"
    } else {
        "PTP"
    };
    if ui
        .add(
            egui::Button::new(format!("🎯 規劃並執行 ({mode_str})"))
                .min_size(Vec2::new(280.0, 28.0)),
        )
        .clicked()
    {
        actions.push(arm_call(
            "move_pose",
            json!({
                "position": view.cart_target_pos,
                "yaw_deg": view.cart_target_yaw_deg,
                "planner": view.planner_choice,
            }),
        ));
    }

    // Fine Cartesian step jog buttons (+/- 35mm)
    ui.add_space(4.0);
    ui.label(RichText::new("微調寸動 Step Jog (±35 mm · DLS IK)").size(10.5).color(C_MUTED));
    for (axis_lbl, delta) in [
        ("X", [0.035_f32, 0.0, 0.0]),
        ("Y", [0.0, 0.035, 0.0]),
        ("Z", [0.0, 0.0, 0.035]),
    ] {
        ui.horizontal(|ui| {
            if ui.small_button(format!("-{axis_lbl}")).clicked() {
                let p = snap.tcp_pose.position - glam::Vec3::from_array(delta);
                view.cart_target_pos = p.to_array();
                actions.push(arm_call(
                    "move_pose",
                    json!({
                        "position": view.cart_target_pos,
                        "yaw_deg": view.cart_target_yaw_deg,
                        "planner": "PILZ_LIN",
                    }),
                ));
            }
            if ui.small_button(format!("+{axis_lbl}")).clicked() {
                let p = snap.tcp_pose.position + glam::Vec3::from_array(delta);
                view.cart_target_pos = p.to_array();
                actions.push(arm_call(
                    "move_pose",
                    json!({
                        "position": view.cart_target_pos,
                        "yaw_deg": view.cart_target_yaw_deg,
                        "planner": "PILZ_LIN",
                    }),
                ));
            }
        });
    }
    if !snap.last_ik_note.is_empty() {
        ui.label(RichText::new(snap.last_ik_note).size(10.5).color(C_AMBER));
    }
}

fn draw_tab_sensors_hil(ui: &mut egui::Ui, snap: &HudSnapshot<'_>, actions: &mut Vec<Action>) {
    let s = snap.sensors;

    // 1. Live Fault Injection Panel (Interview Demonstration Controls)
    egui::Frame::new()
        .fill(Color32::from_rgb(32, 24, 28))
        .corner_radius(6.0)
        .inner_margin(egui::Margin::same(8))
        .show(ui, |ui| {
            ui.label(
                RichText::new("實境故障注入測試 (HIL Fault Injection)")
                    .strong()
                    .size(11.5)
                    .color(C_AMBER),
            );
            let mut cam_off = s.faults.camera_offline;
            if ui
                .checkbox(&mut cam_off, "頂置 RGB-D 相機離線/遮蔽 (拒絕盲抓)")
                .changed()
            {
                actions.push(arm_call("set_sensor_fault", json!({"camera_offline": cam_off})));
            }
            let mut curtain = s.faults.light_curtain_breach;
            if ui
                .checkbox(&mut curtain, "人員闖入安全光柵 (觸發 Safety PLC STO)")
                .changed()
            {
                actions.push(arm_call(
                    "set_sensor_fault",
                    json!({"light_curtain_breach": curtain}),
                ));
            }
            let mut ft_spike = s.faults.ft_collision_spike;
            if ui
                .checkbox(&mut ft_spike, "6軸 F/T 末端碰撞過載 >25N (觸發 STO)")
                .changed()
            {
                actions.push(arm_call(
                    "set_sensor_fault",
                    json!({"ft_collision_spike": ft_spike}),
                ));
            }
            let mut slip = s.faults.force_slip_drop;
            if ui
                .checkbox(&mut slip, "模擬夾爪滑脫／夾空 (行程 0mm 中止搬運)")
                .changed()
            {
                actions.push(arm_call("set_sensor_fault", json!({"force_slip_drop": slip})));
            }
            if ui.small_button("↺ 清除全部模擬故障").clicked() {
                actions.push(arm_call("set_sensor_fault", json!({"clear_all": true})));
                if snap.safety.estop_latched {
                    actions.push(arm_call("estop", json!({"active": false})));
                }
            }
        });

    // 2. Overhead RGB-D Vision Camera (Hand-Eye)
    egui::Frame::new()
        .fill(C_CARD_BG)
        .corner_radius(6.0)
        .inner_margin(egui::Margin::same(8))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new("頂置 RGB-D 視覺相機 (Hand-Eye)").strong().size(11.0).color(C_CYAN));
                let (c, t) = if s.vision.online {
                    (C_MINT, "ONLINE")
                } else {
                    (C_RED, "OFFLINE")
                };
                ui.label(RichText::new(t).monospace().size(10.5).color(c));
            });
            ui.label(
                RichText::new(format!(
                    "深度障礙掃描: {} · 雜訊 σ={:.1}mm",
                    if s.vision.depth_obstacle_detected {
                        "偵測到隔板"
                    } else {
                        "無障礙"
                    },
                    s.vision.noise_sigma_mm
                ))
                .size(10.5)
                .color(C_MUTED),
            );
            for det in &s.vision.detections {
                let p = det.estimated_pos_ros * 1000.0;
                let st_col = if det.occluded { C_AMBER } else { C_MINT };
                let st_txt = if det.occluded { "遮擋保持" } else { "鎖定" };
                ui.label(
                    RichText::new(format!(
                        "{}: ({:.0},{:.0},{:.0})mm [{}]",
                        det.label, p.x, p.y, p.z, st_txt
                    ))
                    .size(10.0)
                    .color(st_col),
                );
            }
        });

    // 3. Servo Gripper Feedback + 6-Axis F/T Sensor
    egui::Frame::new()
        .fill(C_CARD_BG)
        .corner_radius(6.0)
        .inner_margin(egui::Margin::same(8))
        .show(ui, |ui| {
            let (g_col, g_txt) = match s.gripper.status {
                GraspStatus::Open => (C_MUTED, "OPEN 張開"),
                GraspStatus::Closing => (C_CYAN, "CLOSING 閉合中"),
                GraspStatus::GraspVerified => (C_MINT, "VERIFIED 夾持確認"),
                GraspStatus::EmptyOrSlip => (C_RED, "EMPTY/SLIP 夾空滑脫"),
            };
            ui.label(RichText::new(format!("伺服電爪回授: {g_txt}")).strong().size(11.0).color(g_col));
            ui.label(
                RichText::new(format!(
                    "行程 Stroke: {:>4.1} mm · 電流 Current: {:>4.2} A",
                    s.gripper.stroke_mm, s.gripper.current_amp
                ))
                .size(10.5)
                .color(C_MUTED),
            );
            ui.separator();
            let f_col = if s.wrench.overload_fault {
                C_RED
            } else if s.wrench.contact_detected {
                C_AMBER
            } else {
                C_CYAN
            };
            ui.label(
                RichText::new(format!(
                    "6軸 F/T 感測器 (|F|={:.1} N)",
                    s.wrench.force_magnitude()
                ))
                .strong()
                .size(11.0)
                .color(f_col),
            );
            ui.label(
                RichText::new(format!(
                    "F:[{:>+5.1},{:>+5.1},{:>+5.1}]N  T:[{:>+4.2},{:>+4.2},{:>+4.2}]Nm",
                    s.wrench.force_n[0],
                    s.wrench.force_n[1],
                    s.wrench.force_n[2],
                    s.wrench.torque_nm[0],
                    s.wrench.torque_nm[1],
                    s.wrench.torque_nm[2],
                ))
                .monospace()
                .size(9.8),
            );
            draw_fz_sparkline(ui, snap.fz_history);
        });

    // 4. Safety PLC + Light Curtain + 6-ch Photoelectric Tray Presence DI
    egui::Frame::new()
        .fill(C_CARD_BG)
        .corner_radius(6.0)
        .inner_margin(egui::Margin::same(8))
        .show(ui, |ui| {
            let lc_col = if s.plc.light_curtain_breached { C_RED } else { C_MINT };
            let lc_txt = if s.plc.light_curtain_breached {
                "BREACHED 人員闖入 (STO 斷電)"
            } else {
                "CLEAR 安全"
            };
            ui.label(RichText::new(format!("安全光柵 Safety PLC: {lc_txt}")).size(10.5).color(lc_col));
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(if s.conveyor.enabled {
                        "光電感測 DI:"
                    } else {
                        "光電料盤 DI:"
                    })
                    .size(10.5)
                    .color(C_MUTED),
                );
                for (i, &on) in s.plc.tray_presence_di.iter().enumerate() {
                    let lbl = if i < 3 {
                        format!("I{}", i + 1)
                    } else {
                        format!("O{}", i - 2)
                    };
                    let col = if on { C_MINT } else { Color32::from_rgb(75, 85, 92) };
                    ui.label(RichText::new(format!("●{lbl}")).monospace().size(10.0).color(col));
                }
            });
            if s.conveyor.enabled {
                let c_col = if snap.safety.estop_latched {
                    C_RED
                } else if s.conveyor.running {
                    C_MINT
                } else {
                    C_AMBER
                };
                ui.label(
                    RichText::new(format!(
                        "輸送帶編碼器: {:.0} mm/s · {:.2} m ({} ticks)",
                        s.conveyor.speed_mps * 1000.0,
                        s.conveyor.encoder_pos_m,
                        s.conveyor.encoder_ticks
                    ))
                    .size(10.0)
                    .color(c_col),
                );
            }
        });
}

fn draw_right_telemetry(
    ctx: &egui::Context,
    snap: &HudSnapshot<'_>,
    view: &mut UiViewState,
    actions: &mut Vec<Action>,
) {
    egui::SidePanel::right("arm_telemetry")
        .resizable(false)
        .exact_width(308.0)
        .frame(
            egui::Frame::side_top_panel(&ctx.style())
                .fill(C_PANEL_BG)
                .inner_margin(egui::Margin::same(10)),
        )
        .show(ctx, |ui| {
            ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);

            egui::ScrollArea::vertical()
                .auto_shrink([false, false])
                .show(ui, |ui| {
            // Top Docked Overhead RGB-D Vision Camera & Perception Pipeline
            draw_embedded_camera_card(ui, snap, view);

            ui.add_space(2.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("安全與即時遙測 TELEMETRY")
                        .strong()
                        .size(12.5)
                        .color(C_CYAN),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.small_button("↺ 重設視角").clicked() {
                        actions.push(reset_camera_action());
                    }
                });
            });
            ui.separator();

            // Safety Supervisor LED Card
            let (badge_bg, badge_txt) = match snap.safety.level {
                SafetyLevel::Normal => (Color32::from_rgb(20, 96, 68), "SAFE · 正常運行"),
                SafetyLevel::Warning => (Color32::from_rgb(156, 108, 18), "WARN · 接近限制/奇異點"),
                SafetyLevel::Fault => (Color32::from_rgb(175, 42, 48), "FAULT · 安全邊界違規"),
                SafetyLevel::Estop => (Color32::from_rgb(200, 26, 36), "E-STOP · 急停鎖定"),
            };
            egui::Frame::new()
                .fill(badge_bg)
                .corner_radius(5.0)
                .inner_margin(egui::Margin::symmetric(8, 5))
                .show(ui, |ui| {
                    ui.label(RichText::new(badge_txt).strong().size(12.0).color(Color32::WHITE));
                    if let Some(reason) = &snap.safety.reason {
                        ui.label(RichText::new(reason).size(10.5).color(Color32::from_rgb(250, 240, 210)));
                    }
                });

            // TCP Pose readout (ROS base_link frame)
            egui::Frame::new()
                .fill(C_CARD_BG)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::same(8))
                .show(ui, |ui| {
                    ui.label(RichText::new("TCP 位姿 (ROS Z-up base_link)").size(11.0).color(C_MUTED));
                    let p = snap.tcp_pose.position * 1000.0;
                    let rpy = snap.tcp_pose.rpy();
                    ui.label(
                        RichText::new(format!("X {:>6.1}  Y {:>6.1}  Z {:>6.1} mm", p.x, p.y, p.z))
                            .monospace()
                            .size(11.0),
                    );
                    ui.label(
                        RichText::new(format!(
                            "R {:>5.1}° P {:>5.1}° Y {:>5.1}°",
                            rpy[0].to_degrees(),
                            rpy[1].to_degrees(),
                            rpy[2].to_degrees()
                        ))
                        .monospace()
                        .size(11.0)
                        .color(C_MINT),
                    );
                    let data_src = match snap.backend {
                        ControlBackend::StandaloneRust => "Rust 120Hz",
                        ControlBackend::Ros2MoveIt => snap.ros.joint_source.as_str(),
                    };
                    ui.label(
                        RichText::new(format!(
                            "障礙距離: {:.0} mm · 資料源: {}",
                            (snap.safety.min_obstacle_clearance_m * 1000.0).min(999.0),
                            data_src
                        ))
                        .size(10.5)
                        .color(C_MUTED),
                    );
                });

            // Yoshikawa Manipulability Sparkline Plot
            egui::Frame::new()
                .fill(C_CARD_BG)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::same(8))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("操作度 Manipulability w(q)").size(11.0).color(C_MUTED));
                        let m_color = if snap.safety.singularity_warning {
                            C_AMBER
                        } else {
                            C_MINT
                        };
                        ui.label(
                            RichText::new(format!("{:.4}", snap.safety.manipulability))
                                .monospace()
                                .strong()
                                .color(m_color),
                        );
                    });
                    draw_manip_sparkline(ui, snap.manip_history);
                });

            // Joint Utilization Bars (Angle & Velocity)
            egui::Frame::new()
                .fill(C_CARD_BG)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::same(8))
                .show(ui, |ui| {
                    ui.label(RichText::new("6 軸關節負載與限位 Margin").size(11.0).color(C_MUTED));
                    for (i, spec) in FANUC_M10IA_JOINTS.iter().enumerate() {
                        let frac = ((snap.joints[i] - spec.lower) / (spec.upper - spec.lower))
                            .clamp(0.0, 1.0);
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "J{} {:>+6.1}°",
                                    i + 1,
                                    snap.joints[i].to_degrees()
                                ))
                                .monospace()
                                .size(10.5),
                            );
                            let bar_color = if snap.safety.soft_limit_joints[i] {
                                C_AMBER
                            } else {
                                C_CYAN
                            };
                            ui.add(
                                egui::ProgressBar::new(frac)
                                    .desired_width(110.0)
                                    .desired_height(7.0)
                                    .fill(bar_color),
                            );
                            ui.label(
                                RichText::new(format!("{:>4.1}", snap.velocities[i].abs()))
                                    .monospace()
                                    .size(9.5)
                                    .color(C_MUTED),
                            );
                        });
                    }
                });

            // Compact Live HIL Sensor Telemetry Strip
            egui::Frame::new()
                .fill(C_CARD_BG)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::same(8))
                .show(ui, |ui| {
                    let s = snap.sensors;
                    ui.label(RichText::new("外部感測器 HIL 摘要").size(11.0).color(C_MUTED));
                    let v_col = if s.vision.online { C_MINT } else { C_RED };
                    let lc_col = if s.plc.light_curtain_breached { C_RED } else { C_MINT };
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!(
                                "視覺:{}/3",
                                s.vision.detections.len()
                            ))
                            .size(10.5)
                            .color(v_col),
                        );
                        ui.label(
                            RichText::new(format!(
                                "光柵:{}",
                                if s.plc.light_curtain_breached { "闖入" } else { "安全" }
                            ))
                            .size(10.5)
                            .color(lc_col),
                        );
                        ui.label(
                            RichText::new(format!(
                                "Fz:{:>+5.1}N",
                                s.wrench.force_n[2]
                            ))
                            .monospace()
                            .size(10.5)
                            .color(if s.wrench.overload_fault { C_RED } else { C_CYAN }),
                        );
                    });
                    ui.label(
                        RichText::new(format!(
                            "電爪:{:.0}mm / {:.2}A · 料盤DI:{}/6",
                            s.gripper.stroke_mm,
                            s.gripper.current_amp,
                            s.plc.tray_presence_di.iter().filter(|&&b| b).count()
                        ))
                        .size(10.5)
                        .color(C_MUTED),
                    );
                });

            // 3D Overlay toggles
            egui::Frame::new()
                .fill(C_CARD_BG)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::same(8))
                .show(ui, |ui| {
                    ui.label(RichText::new("3D 數位孿生可視化圖層").size(11.0).color(C_MUTED));
                    let mut axes = snap.show_axes;
                    let mut fence = snap.show_fence;
                    let mut traj = snap.show_trajectory;
                    let mut vf = snap.virtual_fence_enabled;
                    let mut s3d = snap.show_sensors_3d;
                    let mut changed = false;
                    changed |= ui.checkbox(&mut axes, "關節與 TCP 座標軸 (TF Axes)").changed();
                    changed |= ui.checkbox(&mut fence, "顯示工作空間安全圍籬").changed();
                    changed |= ui.checkbox(&mut traj, "顯示規劃軌跡線 (Trajectory)").changed();
                    changed |= ui.checkbox(&mut s3d, "顯示視覺視錐、光柵與力向量").changed();
                    changed |= ui.checkbox(&mut vf, "啟用虛擬安全圍籬防護").changed();
                    if changed {
                        actions.push(arm_call(
                            "set_overlays",
                            json!({
                                "axes": axes,
                                "fence": fence,
                                "trajectory": traj,
                                "virtual_fence": vf,
                                "sensors_3d": s3d,
                            }),
                        ));
                    }
                });

            ui.add_space(4.0);
            let arch_btn = egui::Button::new(
                RichText::new("📐 業界架構分層：自研 vs 現成套件")
                    .strong()
                    .color(Color32::BLACK),
            )
            .fill(C_MINT)
            .min_size(Vec2::new(272.0, 28.0));
            if ui.add(arch_btn).clicked() {
                view.show_architecture_modal = !view.show_architecture_modal;
            }

            if !snap.ros.last_message.is_empty() {
                ui.add_space(2.0);
                ui.label(
                    RichText::new(format!("ROS2: {}", snap.ros.last_message))
                        .size(10.0)
                        .color(C_MUTED),
                );
            }
            });
        });
}

fn draw_fz_sparkline(ui: &mut egui::Ui, history: &VecDeque<f32>) {
    let desired = Vec2::new(268.0, 34.0);
    let (rect, _) = ui.allocate_exact_size(desired, egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, Color32::from_rgb(10, 16, 22));

    let zero_y = rect.center().y;
    painter.line_segment(
        [egui::pos2(rect.left(), zero_y), egui::pos2(rect.right(), zero_y)],
        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(120, 140, 150, 90)),
    );

    if history.len() >= 2 {
        let n = history.len();
        let range = 25.0_f32;
        let pts: Vec<egui::Pos2> = history
            .iter()
            .enumerate()
            .map(|(i, &fz)| {
                let x = rect.left() + (i as f32 / (n - 1) as f32) * rect.width();
                let norm = (fz / range).clamp(-1.0, 1.0);
                let y = zero_y - norm * (rect.height() * 0.45);
                egui::pos2(x, y)
            })
            .collect();
        painter.add(egui::Shape::line(pts, Stroke::new(1.5_f32, C_CYAN)));
    }
}

fn draw_manip_sparkline(ui: &mut egui::Ui, history: &VecDeque<f32>) {
    let desired = Vec2::new(258.0, 40.0);
    let (rect, _) = ui.allocate_exact_size(desired, egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, Color32::from_rgb(10, 16, 22));

    let max_val = 0.35_f32;
    // Singularity warning threshold horizontal guide line (w = 0.035).
    let warn_y = rect.bottom() - (0.035 / max_val) * rect.height();
    painter.line_segment(
        [egui::pos2(rect.left(), warn_y), egui::pos2(rect.right(), warn_y)],
        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(248, 190, 68, 120)),
    );

    if history.len() >= 2 {
        let n = history.len();
        let pts: Vec<egui::Pos2> = history
            .iter()
            .enumerate()
            .map(|(i, &w)| {
                let x = rect.left() + (i as f32 / (n - 1) as f32) * rect.width();
                let y = rect.bottom() - (w.clamp(0.0, max_val) / max_val) * rect.height();
                egui::pos2(x, y)
            })
            .collect();
        painter.add(egui::Shape::line(pts, Stroke::new(1.6_f32, C_MINT)));
    }
}

fn draw_bottom_hint_bar(ctx: &egui::Context, snap: &HudSnapshot<'_>) {
    egui::Area::new(egui::Id::new("arm_bottom_bar"))
        .anchor(Align2::CENTER_BOTTOM, [18.0, -8.0])
        .interactable(false)
        .show(ctx, |ui| {
            egui::Frame::new()
                .fill(Color32::from_rgba_unmultiplied(10, 18, 24, 210))
                .corner_radius(5.0)
                .inner_margin(egui::Margin::symmetric(12, 5))
                .show(ui, |ui| {
                    let mode_badge = match snap.backend {
                        ControlBackend::StandaloneRust => "MODE: Standalone Rust 120Hz",
                        ControlBackend::Ros2MoveIt => "MODE: ROS 2 Humble + MoveIt 2 + ros2_control",
                    };
                    ui.label(
                        RichText::new(format!(
                            "{mode_badge}  |  左鍵:旋轉  滾輪:縮放  右鍵工作台:移動  Shift+右鍵:貼桌  G:夾爪  Space:急停"
                        ))
                        .size(10.8)
                        .color(Color32::from_rgb(205, 224, 228)),
                    );
                });
        });
}

fn depth_to_heatmap(depth_m: f32) -> Color32 {
    // Near (~0.45 m) = warm yellow/orange, mid (~1.00 m) = cyan/green, far (floor) = deep navy.
    let t = ((depth_m - 0.45) / (CAMERA_POS_ROS.z - 0.45)).clamp(0.0, 1.0);
    if t < 0.35 {
        let k = t / 0.35;
        Color32::from_rgb(
            245,
            (215.0 - 95.0 * k) as u8,
            (60.0 + 40.0 * k) as u8,
        )
    } else if t < 0.70 {
        let k = (t - 0.35) / 0.35;
        Color32::from_rgb(
            (245.0 * (1.0 - k) + 40.0 * k) as u8,
            (120.0 + 95.0 * k) as u8,
            (100.0 + 115.0 * k) as u8,
        )
    } else {
        let k = (t - 0.70) / 0.30;
        Color32::from_rgb(
            (40.0 * (1.0 - k) + 18.0 * k) as u8,
            (215.0 * (1.0 - k) + 34.0 * k) as u8,
            (215.0 * (1.0 - k) + 74.0 * k) as u8,
        )
    }
}

fn draw_embedded_camera_card(ui: &mut egui::Ui, snap: &HudSnapshot<'_>, view: &mut UiViewState) {
    egui::Frame::new()
        .fill(Color32::from_rgb(13, 21, 28))
        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(42, 70, 86)))
        .corner_radius(6.0)
        .inner_margin(egui::Margin::same(7))
        .show(ui, |ui| {
            ui.spacing_mut().item_spacing = Vec2::new(4.0, 4.0);

            // Header bar with collapse/expand toggle
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("📷 頂置 RGB-D 視覺相機")
                        .strong()
                        .size(12.0)
                        .color(C_CYAN),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let toggle_lbl = if view.show_camera_pip { "收合" } else { "展開" };
                    if ui.small_button(toggle_lbl).clicked() {
                        view.show_camera_pip = !view.show_camera_pip;
                    }
                    let (st_col, st_txt) = if snap.sensors.vision.online {
                        (C_MINT, "15Hz")
                    } else {
                        (C_RED, "OFF")
                    };
                    ui.label(RichText::new(st_txt).monospace().size(9.5).color(st_col));
                });
            });

            if !view.show_camera_pip {
                return;
            }

            // 1. Camera View Mode Switcher + Resolution tag
            ui.horizontal(|ui| {
                ui.selectable_value(&mut view.camera_mode, CameraViewMode::Rgb, "RGB+偵測");
                ui.selectable_value(&mut view.camera_mode, CameraViewMode::Depth, "Depth");
                ui.selectable_value(&mut view.camera_mode, CameraViewMode::Mask, "Mask");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(RichText::new("640×480").monospace().size(9.0).color(C_MUTED));
                });
            });

            // 2. Live Simulated Overhead Camera Canvas (mapped from 640x480 pinhole sensor)
            let canvas_w = ui.available_width().clamp(220.0, 268.0);
            let canvas_size = Vec2::new(canvas_w, (canvas_w * 0.66).round());
            let (rect, _) = ui.allocate_exact_size(canvas_size, egui::Sense::hover());
            let painter = ui.painter_at(rect);

            let uv_to_screen = |uv: [f32; 2]| -> egui::Pos2 {
                egui::pos2(
                    rect.left() + (uv[0] / CAM_WIDTH) * rect.width(),
                    rect.top() + (uv[1] / CAM_HEIGHT) * rect.height(),
                )
            };
            let proj_box = |min_ros: glam::Vec3, max_ros: glam::Vec3, z_top: f32| -> Option<egui::Rect> {
                let (a, _, _) = project_base_to_pixel(glam::Vec3::new(max_ros.x, max_ros.y, z_top))?;
                let (b, _, _) = project_base_to_pixel(glam::Vec3::new(min_ros.x, min_ros.y, z_top))?;
                let pa = uv_to_screen(a);
                let pb = uv_to_screen(b);
                Some(egui::Rect::from_two_pos(pa, pb))
            };

            if !snap.sensors.vision.online {
                painter.rect_filled(rect, 4.0, Color32::from_rgb(16, 12, 16));
                painter.rect_stroke(
                    rect,
                    4.0,
                    Stroke::new(1.5_f32, C_RED),
                    egui::StrokeKind::Inside,
                );
                painter.text(
                    rect.center() - Vec2::new(0.0, 9.0),
                    Align2::CENTER_CENTER,
                    "NO SIGNAL · CAMERA OFFLINE",
                    egui::FontId::monospace(10.5),
                    C_RED,
                );
                painter.text(
                    rect.center() + Vec2::new(0.0, 9.0),
                    Align2::CENTER_CENTER,
                    "相機離線／遮蔽 — 禁止盲抓",
                    egui::FontId::proportional(10.0),
                    C_AMBER,
                );
            } else {
                // Background floor
                let bg = match view.camera_mode {
                    CameraViewMode::Rgb => Color32::from_rgb(18, 22, 27),
                    CameraViewMode::Depth => depth_to_heatmap(CAMERA_POS_ROS.z),
                    CameraViewMode::Mask => Color32::from_rgb(8, 10, 14),
                };
                painter.rect_filled(rect, 4.0, bg);

                // Workbench top surface
                if let Some(tbl) = proj_box(
                    glam::Vec3::new(TABLE_FOOTPRINT_MIN[0], TABLE_FOOTPRINT_MIN[1], TABLE_TOP_Z_ROS),
                    glam::Vec3::new(TABLE_FOOTPRINT_MAX[0], TABLE_FOOTPRINT_MAX[1], TABLE_TOP_Z_ROS),
                    TABLE_TOP_Z_ROS,
                ) {
                    let tbl_col = match view.camera_mode {
                        CameraViewMode::Rgb => Color32::from_rgb(56, 63, 72),
                        CameraViewMode::Depth => depth_to_heatmap(CAMERA_POS_ROS.z - TABLE_TOP_Z_ROS),
                        CameraViewMode::Mask => Color32::from_rgb(16, 20, 26),
                    };
                    painter.rect_filled(tbl, 2.0, tbl_col);
                    painter.rect_stroke(
                        tbl,
                        2.0,
                        Stroke::new(1.0_f32, Color32::from_rgb(90, 102, 115)),
                        egui::StrokeKind::Inside,
                    );
                }

                // Inbound lane (either motorized conveyor belt with animated slats OR static tray) + Outbound tray
                if snap.conveyor.enabled {
                    if let Some(belt_r) = proj_box(
                        glam::Vec3::new(
                            CONVEYOR_X_MIN,
                            CONVEYOR_Y_CENTER - CONVEYOR_Y_HALF_W,
                            CONVEYOR_TOP_Z_ROS,
                        ),
                        glam::Vec3::new(
                            CONVEYOR_X_MAX,
                            CONVEYOR_Y_CENTER + CONVEYOR_Y_HALF_W,
                            CONVEYOR_TOP_Z_ROS,
                        ),
                        CONVEYOR_TOP_Z_ROS,
                    ) {
                        let belt_col = match view.camera_mode {
                            CameraViewMode::Rgb => Color32::from_rgb(24, 30, 38),
                            CameraViewMode::Depth => {
                                depth_to_heatmap(CAMERA_POS_ROS.z - CONVEYOR_TOP_Z_ROS)
                            }
                            CameraViewMode::Mask => Color32::from_rgb(14, 22, 30),
                        };
                        painter.rect_filled(belt_r, 2.0, belt_col);
                        painter.rect_stroke(
                            belt_r,
                            2.0,
                            Stroke::new(1.1_f32, Color32::from_rgb(95, 118, 134)),
                            egui::StrokeKind::Inside,
                        );
                        // Animated belt slats moving upward (+X_base) synced to rotary encoder
                        const SLATS: usize = 8;
                        let blen = CONVEYOR_X_MAX - CONVEYOR_X_MIN;
                        let pitch = blen / SLATS as f32;
                        let ph = snap.conveyor.encoder_pos_m.rem_euclid(pitch);
                        for k in 0..SLATS {
                            let sx = CONVEYOR_X_MIN + ph + k as f32 * pitch;
                            if (CONVEYOR_X_MIN + 0.01..=CONVEYOR_X_MAX - 0.01).contains(&sx) {
                                if let (Some((a, _, _)), Some((b, _, _))) = (
                                    project_base_to_pixel(glam::Vec3::new(
                                        sx,
                                        CONVEYOR_Y_CENTER - CONVEYOR_Y_HALF_W + 0.01,
                                        CONVEYOR_TOP_Z_ROS + 0.002,
                                    )),
                                    project_base_to_pixel(glam::Vec3::new(
                                        sx,
                                        CONVEYOR_Y_CENTER + CONVEYOR_Y_HALF_W - 0.01,
                                        CONVEYOR_TOP_Z_ROS + 0.002,
                                    )),
                                ) {
                                    painter.line_segment(
                                        [uv_to_screen(a), uv_to_screen(b)],
                                        Stroke::new(
                                            1.0_f32,
                                            Color32::from_rgba_unmultiplied(120, 155, 178, 95),
                                        ),
                                    );
                                }
                            }
                        }
                        // Cyan tracking window markers (CONVEYOR_TRACK_X_MIN..CONVEYOR_TRACK_X_MAX)
                        for x_line in [CONVEYOR_TRACK_X_MIN, CONVEYOR_TRACK_X_MAX] {
                            if let (Some((a, _, _)), Some((b, _, _))) = (
                                project_base_to_pixel(glam::Vec3::new(
                                    x_line,
                                    CONVEYOR_Y_CENTER - CONVEYOR_Y_HALF_W,
                                    CONVEYOR_TOP_Z_ROS + 0.003,
                                )),
                                project_base_to_pixel(glam::Vec3::new(
                                    x_line,
                                    CONVEYOR_Y_CENTER + CONVEYOR_Y_HALF_W,
                                    CONVEYOR_TOP_Z_ROS + 0.003,
                                )),
                            ) {
                                painter.line_segment(
                                    [uv_to_screen(a), uv_to_screen(b)],
                                    Stroke::new(1.2_f32, C_CYAN),
                                );
                            }
                        }
                        painter.text(
                            egui::pos2(belt_r.center().x, belt_r.top() - 2.0),
                            Align2::CENTER_BOTTOM,
                            format!("BELT {:.0}mm/s", snap.sensors.conveyor.speed_mps * 1000.0),
                            egui::FontId::monospace(7.8),
                            C_CYAN,
                        );
                    }
                    if view.camera_mode == CameraViewMode::Rgb {
                        if let Some(out_tray) = proj_box(
                            glam::Vec3::new(0.58, -0.44, TABLE_TOP_Z_ROS),
                            glam::Vec3::new(1.02, -0.24, TABLE_TOP_Z_ROS),
                            TABLE_TOP_Z_ROS + 0.005,
                        ) {
                            painter.rect_filled(out_tray, 2.0, Color32::from_rgb(30, 78, 66));
                        }
                    }
                } else if view.camera_mode == CameraViewMode::Rgb {
                    if let Some(in_tray) = proj_box(
                        glam::Vec3::new(0.58, 0.24, TABLE_TOP_Z_ROS),
                        glam::Vec3::new(1.02, 0.44, TABLE_TOP_Z_ROS),
                        TABLE_TOP_Z_ROS + 0.005,
                    ) {
                        painter.rect_filled(in_tray, 2.0, Color32::from_rgb(36, 68, 94));
                    }
                    if let Some(out_tray) = proj_box(
                        glam::Vec3::new(0.58, -0.44, TABLE_TOP_Z_ROS),
                        glam::Vec3::new(1.02, -0.24, TABLE_TOP_Z_ROS),
                        TABLE_TOP_Z_ROS + 0.005,
                    ) {
                        painter.rect_filled(out_tray, 2.0, Color32::from_rgb(30, 78, 66));
                    }
                }

                // Center obstacle wall projected from top face (depth = CAMERA_POS_ROS.z - max.z)
                let mut obs_label_pos: Option<(egui::Pos2, f32)> = None;
                if snap.obstacle_enabled {
                    if let Some(wall_r) = proj_box(
                        OBSTACLE_WALL_BOX.min,
                        OBSTACLE_WALL_BOX.max,
                        OBSTACLE_WALL_BOX.max.z,
                    ) {
                        let obs_d = CAMERA_POS_ROS.z - OBSTACLE_WALL_BOX.max.z;
                        let w_col = match view.camera_mode {
                            CameraViewMode::Rgb => Color32::from_rgb(220, 152, 34),
                            CameraViewMode::Depth => depth_to_heatmap(obs_d),
                            CameraViewMode::Mask => Color32::from_rgba_unmultiplied(248, 170, 42, 190),
                        };
                        painter.rect_filled(wall_r, 1.0, w_col);
                        painter.rect_stroke(
                            wall_r,
                            1.0,
                            Stroke::new(1.2_f32, C_AMBER),
                            egui::StrokeKind::Outside,
                        );
                        obs_label_pos = Some((egui::pos2(wall_r.center().x, wall_r.top() - 2.0), obs_d));
                    }
                }

                // All 3 workpieces projected through exact pinhole camera model with true SE(2) yaw!
                for wp in snap.workpieces {
                    let h = 0.034_f32;
                    let (s, c) = wp.yaw_rad.sin_cos();
                    let rot_local = |lx: f32, ly: f32| -> glam::Vec3 {
                        glam::Vec3::new(
                            wp.position_ros.x + lx * c - ly * s,
                            wp.position_ros.y + lx * s + ly * c,
                            wp.position_ros.z + h,
                        )
                    };
                    let corners = [
                        rot_local(-h, -h),
                        rot_local(h, -h),
                        rot_local(h, h),
                        rot_local(-h, h),
                    ];
                    let poly: Option<Vec<egui::Pos2>> = corners
                        .iter()
                        .map(|&pt| project_base_to_pixel(pt).map(|(uv, _, _)| uv_to_screen(uv)))
                        .collect();
                    if let Some(pts) = poly {
                        let col = match view.camera_mode {
                            CameraViewMode::Rgb => Color32::from_rgb(
                                (wp.color[0] * 255.0) as u8,
                                (wp.color[1] * 255.0) as u8,
                                (wp.color[2] * 255.0) as u8,
                            ),
                            CameraViewMode::Depth => {
                                depth_to_heatmap(CAMERA_POS_ROS.z - (wp.position_ros.z + h))
                            }
                            CameraViewMode::Mask => Color32::from_rgb(225, 250, 255),
                        };
                        painter.add(egui::Shape::convex_polygon(pts, col, Stroke::NONE));
                        // Orientation fiducial bar across top of workpiece
                        if let (Some((a, _, _)), Some((b, _, _))) = (
                            project_base_to_pixel(rot_local(-h * 0.75, 0.0)),
                            project_base_to_pixel(rot_local(h * 0.75, 0.0)),
                        ) {
                            painter.line_segment(
                                [uv_to_screen(a), uv_to_screen(b)],
                                Stroke::new(1.4_f32, Color32::from_rgba_unmultiplied(245, 252, 255, 210)),
                            );
                        }
                    }
                }

                // Live FANUC robot forearm/wrist/gripper silhouette inside camera FOV
                let arm_pts: Vec<Option<(egui::Pos2, f32)>> = [
                    snap.arm_links_ros[3],
                    snap.arm_links_ros[4],
                    snap.arm_links_ros[5],
                    snap.arm_links_ros[6],
                    snap.tcp_pose.position,
                ]
                .iter()
                .map(|&p| project_base_to_pixel(p).map(|(uv, d, _)| (uv_to_screen(uv), d)))
                .collect();

                for pair in arm_pts.windows(2) {
                    if let (Some((a, da)), Some((b, db))) = (pair[0], pair[1]) {
                        let avg_d = (da + db) * 0.5;
                        let col = match view.camera_mode {
                            CameraViewMode::Rgb => Color32::from_rgba_unmultiplied(240, 188, 28, 185),
                            CameraViewMode::Depth => depth_to_heatmap(avg_d),
                            CameraViewMode::Mask => Color32::from_rgba_unmultiplied(90, 100, 112, 150),
                        };
                        painter.line_segment([a, b], Stroke::new(7.0_f32, col));
                    }
                }
                if let Some((tcp_s, d_tcp)) = arm_pts[4] {
                    let g_col = match view.camera_mode {
                        CameraViewMode::Depth => depth_to_heatmap(d_tcp),
                        _ => Color32::from_rgb(205, 220, 232),
                    };
                    painter.circle_filled(tcp_s, 4.5, g_col);
                    painter.circle_stroke(tcp_s, 6.0, Stroke::new(1.1_f32, C_MINT));
                }

                // Draw obstacle depth tag above wall after arm silhouette so it stays legible.
                if let Some((pos, obs_d)) = obs_label_pos {
                    let badge = egui::Rect::from_center_size(
                        pos - Vec2::new(0.0, 5.5),
                        Vec2::new(62.0, 11.0),
                    );
                    painter.rect_filled(badge, 2.0, Color32::from_rgba_unmultiplied(12, 16, 22, 210));
                    painter.text(
                        badge.center(),
                        Align2::CENTER_CENTER,
                        format!("OBS d={obs_d:.2}m"),
                        egui::FontId::monospace(8.0),
                        C_AMBER,
                    );
                }

                // CV Detection Overlays: pixel bounding boxes, centroids (u, v), and depth d
                for det in &snap.sensors.vision.detections {
                    let p_min = uv_to_screen([det.bbox_px[0], det.bbox_px[1]]);
                    let p_max = uv_to_screen([det.bbox_px[2], det.bbox_px[3]]);
                    let b_rect = egui::Rect::from_two_pos(p_min, p_max);
                    let selected = det.workpiece_id == view.camera_inspect_wp;
                    let stroke_col = if det.occluded {
                        C_AMBER
                    } else if selected {
                        C_MINT
                    } else {
                        C_CYAN
                    };
                    painter.rect_stroke(
                        b_rect,
                        1.0,
                        Stroke::new(if selected { 1.8_f32 } else { 1.1_f32 }, stroke_col),
                        egui::StrokeKind::Outside,
                    );
                    let c = uv_to_screen(det.pixel_uv);
                    painter.line_segment(
                        [c - Vec2::new(3.5, 0.0), c + Vec2::new(3.5, 0.0)],
                        Stroke::new(1.1_f32, stroke_col),
                    );
                    painter.line_segment(
                        [c - Vec2::new(0.0, 3.5), c + Vec2::new(0.0, 3.5)],
                        Stroke::new(1.1_f32, stroke_col),
                    );
                    let tag = if det.occluded {
                        format!("WP{} OCCL", det.workpiece_id + 1)
                    } else if det.yaw_rad.abs() > 0.03 {
                        format!("WP{} {:+.0}°", det.workpiece_id + 1, det.yaw_rad.to_degrees())
                    } else {
                        format!("WP{} {:.2}m", det.workpiece_id + 1, det.depth_m)
                    };
                    let (tag_pos, tag_align) = if det.pixel_uv[0] < CAM_CX {
                        if b_rect.left() - rect.left() < 46.0 {
                            (egui::pos2(b_rect.right() + 3.0, b_rect.center().y), Align2::LEFT_CENTER)
                        } else {
                            (egui::pos2(b_rect.left() - 3.0, b_rect.center().y), Align2::RIGHT_CENTER)
                        }
                    } else if rect.right() - b_rect.right() < 46.0 {
                        (egui::pos2(b_rect.left() - 3.0, b_rect.center().y), Align2::RIGHT_CENTER)
                    } else {
                        (egui::pos2(b_rect.right() + 3.0, b_rect.center().y), Align2::LEFT_CENTER)
                    };
                    painter.text(
                        tag_pos,
                        tag_align,
                        tag,
                        egui::FontId::monospace(8.0),
                        stroke_col,
                    );
                }

                // Optical center crosshair (cx=320, cy=240)
                let oc = uv_to_screen([CAM_CX, CAM_CY]);
                let oc_col = Color32::from_rgba_unmultiplied(255, 255, 255, 95);
                painter.line_segment(
                    [oc - Vec2::new(6.0, 0.0), oc + Vec2::new(6.0, 0.0)],
                    Stroke::new(1.0_f32, oc_col),
                );
                painter.line_segment(
                    [oc - Vec2::new(0.0, 6.0), oc + Vec2::new(0.0, 6.0)],
                    Stroke::new(1.0_f32, oc_col),
                );

                // Depth heatmap legend bar when in Depth mode
                if view.camera_mode == CameraViewMode::Depth {
                    painter.text(
                        egui::pos2(rect.left() + 5.0, rect.bottom() - 3.0),
                        Align2::LEFT_BOTTOM,
                        format!("NEAR 0.45m (暖) <-> FAR {:.2}m (冷)", CAMERA_POS_ROS.z),
                        egui::FontId::proportional(8.8),
                        Color32::WHITE,
                    );
                }
                painter.rect_stroke(
                    rect,
                    4.0,
                    Stroke::new(1.0_f32, Color32::from_rgb(65, 95, 110)),
                    egui::StrokeKind::Inside,
                );
            }

            // 3. Target Selector + Compact Live 4-Step Perception Pipeline Breakdown
            ui.horizontal(|ui| {
                ui.label(RichText::new("定位拆解:").size(10.0).color(C_MUTED));
                for (id, lbl) in [(0, "WP-01"), (1, "WP-02"), (2, "WP-03")] {
                    ui.selectable_value(&mut view.camera_inspect_wp, id, lbl);
                }
            });

            egui::Frame::new()
                .fill(C_CARD_BG)
                .corner_radius(5.0)
                .inner_margin(egui::Margin::same(6))
                .show(ui, |ui| {
                    ui.spacing_mut().item_spacing = Vec2::new(3.0, 2.0);
                    if let Some(det) = snap
                        .sensors
                        .vision
                        .detections
                        .iter()
                        .find(|d| d.workpiece_id == view.camera_inspect_wp)
                    {
                        let p_base = det.estimated_pos_ros * 1000.0;
                        ui.label(
                            RichText::new("① 影像分割 + 對齊深度 + 角度 (u, v, d, θ)")
                                .strong()
                                .size(9.8)
                                .color(C_CYAN),
                        );
                        ui.label(
                            RichText::new(format!(
                                "  u={:.1}, v={:.1} · d={:.3}m · θ={:+.1}° ({})",
                                det.pixel_uv[0],
                                det.pixel_uv[1],
                                det.depth_m,
                                det.yaw_rad.to_degrees(),
                                if det.occluded { "遮擋" } else { "鎖定" }
                            ))
                            .size(9.2),
                        );

                        ui.label(
                            RichText::new(format!(
                                "② 針孔反投影 K^-1 (fx={CAM_FX:.0}, fy={CAM_FY:.0})"
                            ))
                            .strong()
                            .size(9.8)
                            .color(C_CYAN),
                        );
                        ui.label(
                            RichText::new(format!(
                                "  P_cam=[{:>+6.3},{:>+6.3},{:>5.3}] m",
                                det.cam_pos_m.x, det.cam_pos_m.y, det.cam_pos_m.z
                            ))
                            .monospace()
                            .size(9.5),
                        );

                        ui.label(
                            RichText::new("③ 手眼外參 T_base<-cam (Eye-to-Hand)")
                                .strong()
                                .size(9.8)
                                .color(C_MINT),
                        );
                        ui.label(
                            RichText::new(format!(
                                "  X:{:.1} Y:{:+.1} Z:{:.1} mm",
                                p_base.x, p_base.y, p_base.z
                            ))
                            .monospace()
                            .size(9.6)
                            .color(C_MINT),
                        );

                        if snap.conveyor.enabled {
                            ui.label(
                                RichText::new(format!(
                                    "④ 動態追蹤: Enc={:.2}m · v={:.0}mm/s -> X(t)=X0+ΔEnc",
                                    snap.sensors.conveyor.encoder_pos_m,
                                    snap.sensors.conveyor.speed_mps * 1000.0
                                ))
                                .size(9.3)
                                .color(C_AMBER),
                            );
                        } else {
                            ui.label(
                                RichText::new("④ 深度障礙: d<1.05m 投影進 MoveIt 避障")
                                    .size(9.3)
                                    .color(C_MUTED),
                            );
                        }
                    } else {
                        ui.label(
                            RichText::new("相機離線：無偵測資料，任務層禁止盲抓。")
                                .size(10.0)
                                .color(C_RED),
                        );
                    }
                });
        });
}

fn draw_architecture_inspector(
    ctx: &egui::Context,
    snap: &HudSnapshot<'_>,
    view: &mut UiViewState,
) {
    let mut open = view.show_architecture_modal;
    egui::Window::new("業界機器手臂軟體架構分層：自研 (Build) vs 現成套件 (Buy / OSS)")
        .open(&mut open)
        .collapsible(false)
        .resizable(true)
        .default_size([720.0, 440.0])
        .anchor(Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.label(
                RichText::new(
                    "對標工業自動化 / 協作手臂研發團隊實務：底層通訊與通用規劃採用標準 ROS 2 生態，產品差異化、安全防護、產線邏輯與操作 HMI 則為團隊核心自研。",
                )
                .size(12.0)
                .color(C_MUTED),
            );
            ui.add_space(6.0);

            egui::Grid::new("arch_matrix")
                .striped(true)
                .spacing([12.0, 8.0])
                .show(ui, |ui| {
                    ui.label(RichText::new("軟體分層 Layer").strong().color(C_MINT));
                    ui.label(RichText::new("業界定位").strong().color(C_MINT));
                    ui.label(RichText::new("本 Demo 實作元件").strong().color(C_MINT));
                    ui.label(RichText::new("即時狀態").strong().color(C_MINT));
                    ui.end_row();

                    let rows = [
                        (
                            "1. 通訊中介層 Middleware",
                            "現成套件 (OSS)",
                            "ROS 2 Humble DDS (Topics/Services/Actions)",
                            snap.ros.connected,
                        ),
                        (
                            "2. 模型與座標樹 URDF/TF",
                            "現成套件 (OSS)",
                            "fanuc.urdf + SRDF + robot_state_publisher + tf2",
                            snap.ros.connected,
                        ),
                        (
                            "3. 避障與工業規劃 Planner",
                            "現成套件 (OSS)",
                            "MoveIt 2 (OMPL RRTConnect + Pilz PTP/LIN + FCL)",
                            snap.ros.moveit_ready,
                        ),
                        (
                            "4. 硬體抽象與控制 HAL",
                            "現成套件 (OSS)",
                            "ros2_control (joint_trajectory_controller + GenericSystem)",
                            snap.ros.ros2_control_ready,
                        ),
                        (
                            "5. 高頻運動學與伺服核心",
                            "★ 軟體自研 (Rust)",
                            "arm-kinematics (120Hz FK/Jacobian/DLS-IK/Quintic S-Curve)",
                            true,
                        ),
                        (
                            "6. 獨立安全監控 Safety",
                            "★ 軟體自研 (Rust)",
                            "SafetySupervisor (虛擬圍籬/奇異點 w(q)/軟限位/Cat-1 急停)",
                            true,
                        ),
                        (
                            "7. 產線任務編排 Task FSM",
                            "★ 軟體自研 (Rust/Py)",
                            "Pick-and-Place FSM (Approach/LIN/夾爪聯鎖/異常恢復)",
                            true,
                        ),
                        (
                            "8. 數位孿生 HMI 與橋接",
                            "★ 軟體自研 (Axiom)",
                            "Axiom Rust Engine Plugin + Z-up↔Y-up 座標轉換 TCP Bridge",
                            true,
                        ),
                        (
                            "9. 感測器與硬體安全迴路",
                            "硬體選配 + ★自研整合",
                            "RGB-D 視覺(Hand-Eye) / 6軸 F/T / 電爪電流回授 / 安全光柵 STO / 光電 DI",
                            snap.sensors.vision.online && !snap.sensors.plc.sto_active,
                        ),
                    ];

                    for (layer, kind, comp, active) in rows {
                        ui.label(RichText::new(layer).size(11.5));
                        let kind_col = if kind.starts_with('★') { C_AMBER } else { C_CYAN };
                        ui.label(RichText::new(kind).strong().size(11.5).color(kind_col));
                        ui.label(RichText::new(comp).size(11.0));
                        let (st_col, st_txt) = if active {
                            (C_MINT, "● ACTIVE")
                        } else {
                            (C_MUTED, "○ STANDBY")
                        };
                        ui.label(RichText::new(st_txt).monospace().size(11.0).color(st_col));
                        ui.end_row();
                    }
                });

            ui.add_space(10.0);
            ui.label(
                RichText::new(
                    "面試亮點：透過 ros2_control Hardware Interface 解耦真實馬達與模擬；換接真實手臂 (UR / FANUC / TM / EtherCAT) 僅需抽換硬體外掛，上層任務 FSM、安全圍籬與數位孿生 HMI 零改動。",
                )
                .size(11.5)
                .color(C_MINT),
            );
        });
    view.show_architecture_modal = open;
}
