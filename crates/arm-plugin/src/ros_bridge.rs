//! Non-blocking TCP JSONL bridge client connecting the Windows Axiom Digital Twin
//! to the WSL2 ROS 2 Humble MoveIt 2 + ros2_control stack (`127.0.0.1:9100`).
//!
//! **Industry classification: IN-HOUSE CUSTOM ADAPTER (Transport / Digital Twin Bridge)**
//! Runs entirely on a background worker thread so network I/O NEVER blocks Axiom's
//! 120 Hz fixed-step simulation or 60 FPS GPU rendering thread.

use arm_kinematics::{Pose, NUM_JOINTS};
use serde::{Deserialize, Serialize};
use std::io::{BufRead, BufReader, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub const DEFAULT_BRIDGE_ADDR: &str = "127.0.0.1:9100";

/// Commands sent from Axiom (Windows) -> WSL2 ROS 2 bridge node.
#[derive(Clone, Debug, Serialize)]
#[serde(tag = "cmd", rename_all = "snake_case")]
pub enum RosCommand {
    PlanPose {
        planner: String,
        position: [f32; 3],
        orientation: [f32; 4],
        speed: f32,
    },
    PlanJoints {
        planner: String,
        joints: [f32; NUM_JOINTS],
        speed: f32,
    },
    SetObstacle {
        enabled: bool,
    },
    SetConveyor {
        enabled: bool,
        speed: f32,
    },
    SetGripper {
        opening: f32,
    },
    DipGrip {
        target_xy: [f32; 2],
        grasp_z: f32,
        retract_z: f32,
        yaw: f32,
        close: bool,
        workpiece_id: Option<usize>,
        speed: f32,
    },
    RunPickPlace {
        workpiece_id: usize,
        pick: [f32; 3],
        pick_yaw: f32,
        place: [f32; 3],
        speed: f32,
        conveyor_speed: f32,
        return_ready: bool,
    },
    Stop {},
    Estop {
        active: bool,
    },
    SensorTelemetry {
        vision_online: bool,
        detected_positions: Vec<[f32; 3]>,
        /// `[workpiece_id, x, y, z, yaw_rad]` for live ROS 2 conveyor interception.
        detected_items: Vec<[f32; 5]>,
        conveyor_enabled: bool,
        conveyor_speed: f32,
        conveyor_encoder_m: f32,
        force_n: [f32; 3],
        torque_nm: [f32; 3],
        gripper_stroke_mm: f32,
        gripper_current_amp: f32,
        light_curtain_breached: bool,
        sto_active: bool,
        tray_di: [bool; 6],
    },
    Ping {
        seq: u64,
    },
}

impl RosCommand {
    pub fn plan_pose(planner: &str, pose: Pose, speed: f32) -> Self {
        Self::PlanPose {
            planner: planner.to_string(),
            position: pose.position.to_array(),
            orientation: pose.rotation.to_array(),
            speed,
        }
    }
}

/// Incoming telemetry messages pushed from WSL2 ROS 2 -> Windows Axiom.
#[derive(Clone, Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum RosEvent {
    JointState {
        joints: [f32; NUM_JOINTS],
        #[serde(default)]
        velocities: [f32; NUM_JOINTS],
        #[serde(default)]
        source: String,
    },
    Status {
        #[serde(default)]
        moveit_ready: bool,
        #[serde(default)]
        ros2_control_ready: bool,
        #[serde(default)]
        planner: String,
        #[serde(default)]
        state: String,
        #[serde(default)]
        message: String,
        #[serde(default)]
        obstacle_in_scene: bool,
        #[serde(default)]
        last_plan_ms: f32,
    },
    PlannedTrajectory {
        #[serde(default)]
        planner: String,
        points: Vec<[f32; NUM_JOINTS]>,
    },
    Gripper {
        opening: f32,
    },
    WorkpieceGrasp {
        workpiece_id: usize,
        grasped: bool,
        #[serde(default)]
        position: Option<[f32; 3]>,
    },
    TaskProgress {
        phase: String,
        #[serde(default)]
        workpiece_id: usize,
        #[serde(default)]
        message: String,
    },
    TaskDone {
        #[serde(default)]
        workpiece_id: usize,
        ok: bool,
        #[serde(default)]
        message: String,
    },
    Pong {
        seq: u64,
    },
}

/// Live observable state of the ROS 2 bridge (read lock-free/briefly by UI and telemetry).
#[derive(Clone, Debug, Serialize)]
pub struct RosBridgeStatus {
    pub address: String,
    pub connected: bool,
    pub moveit_ready: bool,
    pub ros2_control_ready: bool,
    pub ros_state: String,
    pub active_planner: String,
    pub last_message: String,
    pub obstacle_in_scene: bool,
    pub last_plan_ms: f32,
    pub rx_messages: u64,
    pub tx_messages: u64,
    pub joint_source: String,
}

impl Default for RosBridgeStatus {
    fn default() -> Self {
        Self {
            address: std::env::var("ARM_ROS_BRIDGE_ADDR")
                .unwrap_or_else(|_| DEFAULT_BRIDGE_ADDR.to_string()),
            connected: false,
            moveit_ready: false,
            ros2_control_ready: false,
            ros_state: "OFFLINE".into(),
            active_planner: "OMPL".into(),
            last_message: "Standalone Rust mode (start WSL2 ROS 2 stack to connect)".into(),
            obstacle_in_scene: true,
            last_plan_ms: 0.0,
            rx_messages: 0,
            tx_messages: 0,
            joint_source: "rust_local".into(),
        }
    }
}

enum WorkerControl {
    Connect(String),
    Disconnect,
    Send(RosCommand),
}

/// Latest real-time joint state stored in a single-slot overwrite mailbox
/// (never fills a FIFO queue and never replays stale frames after Alt-Tab / focus pause).
#[derive(Clone, Copy, Debug)]
pub struct LatestJointState {
    pub joints: [f32; NUM_JOINTS],
    pub velocities: [f32; NUM_JOINTS],
}

/// Thread-safe handle owned by `ArmControllerSystem`.
pub struct RosBridgeClient {
    ctrl_tx: mpsc::SyncSender<WorkerControl>,
    event_rx: Mutex<mpsc::Receiver<RosEvent>>,
    latest_joints: Arc<Mutex<Option<LatestJointState>>>,
    latest_trajectory: Arc<Mutex<Option<Vec<[f32; NUM_JOINTS]>>>>,
    status: Arc<Mutex<RosBridgeStatus>>,
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl RosBridgeClient {
    pub fn spawn(auto_connect: bool) -> Self {
        let addr = std::env::var("ARM_ROS_BRIDGE_ADDR")
            .unwrap_or_else(|_| DEFAULT_BRIDGE_ADDR.to_string());
        let (ctrl_tx, ctrl_rx) = mpsc::sync_channel::<WorkerControl>(128);
        let (event_tx, event_rx) = mpsc::sync_channel::<RosEvent>(256);
        let latest_joints = Arc::new(Mutex::new(None));
        let latest_trajectory = Arc::new(Mutex::new(None));
        let status = Arc::new(Mutex::new(RosBridgeStatus {
            address: addr.clone(),
            ..Default::default()
        }));
        let stop = Arc::new(AtomicBool::new(false));

        let worker_status = Arc::clone(&status);
        let worker_joints = Arc::clone(&latest_joints);
        let worker_traj = Arc::clone(&latest_trajectory);
        let worker_stop = Arc::clone(&stop);
        let handle = thread::Builder::new()
            .name("arm-ros2-bridge".into())
            .spawn(move || {
                bridge_worker_loop(
                    addr,
                    auto_connect,
                    ctrl_rx,
                    event_tx,
                    worker_joints,
                    worker_traj,
                    worker_status,
                    worker_stop,
                );
            })
            .ok();

        Self {
            ctrl_tx,
            event_rx: Mutex::new(event_rx),
            latest_joints,
            latest_trajectory,
            status,
            stop,
            handle,
        }
    }

    pub fn latest_joints(&self) -> Option<LatestJointState> {
        self.latest_joints.lock().ok().and_then(|g| *g)
    }

    pub fn take_latest_trajectory(&self) -> Option<Vec<[f32; NUM_JOINTS]>> {
        self.latest_trajectory.lock().ok().and_then(|mut g| g.take())
    }

    pub fn request_connect(&self, addr: Option<String>) {
        let target = addr.unwrap_or_else(|| self.status().address);
        let _ = self.ctrl_tx.try_send(WorkerControl::Connect(target));
    }

    pub fn request_disconnect(&self) {
        let _ = self.ctrl_tx.try_send(WorkerControl::Disconnect);
    }

    pub fn send(&self, cmd: RosCommand) -> bool {
        self.ctrl_tx.try_send(WorkerControl::Send(cmd)).is_ok()
    }

    pub fn status(&self) -> RosBridgeStatus {
        self.status
            .lock()
            .map(|s| s.clone())
            .unwrap_or_default()
    }

    /// Drain all pending events received from WSL2 ROS 2 without blocking.
    pub fn drain_events(&self) -> Vec<RosEvent> {
        let mut out = Vec::new();
        if let Ok(rx) = self.event_rx.lock() {
            while let Ok(ev) = rx.try_recv() {
                out.push(ev);
            }
        }
        out
    }
}

impl Drop for RosBridgeClient {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        let _ = self.ctrl_tx.try_send(WorkerControl::Disconnect);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn bridge_worker_loop(
    mut target_addr: String,
    mut want_connected: bool,
    ctrl_rx: mpsc::Receiver<WorkerControl>,
    event_tx: mpsc::SyncSender<RosEvent>,
    latest_joints: Arc<Mutex<Option<LatestJointState>>>,
    latest_trajectory: Arc<Mutex<Option<Vec<[f32; NUM_JOINTS]>>>>,
    status: Arc<Mutex<RosBridgeStatus>>,
    stop: Arc<AtomicBool>,
) {
    let mut stream_pair: Option<(TcpStream, BufReader<TcpStream>)> = None;
    let mut next_retry = Instant::now();
    let mut line_buf = String::with_capacity(1024);

    while !stop.load(Ordering::Relaxed) {
        // 1. Drain control commands from the simulation thread.
        while let Ok(ctrl) = ctrl_rx.try_recv() {
            match ctrl {
                WorkerControl::Connect(addr) => {
                    target_addr = addr;
                    want_connected = true;
                    stream_pair = None;
                    next_retry = Instant::now();
                    if let Ok(mut s) = status.lock() {
                        s.address = target_addr.clone();
                        s.last_message = format!("Connecting to ROS 2 bridge at {target_addr}...");
                    }
                }
                WorkerControl::Disconnect => {
                    want_connected = false;
                    stream_pair = None;
                    if let Ok(mut s) = status.lock() {
                        s.connected = false;
                        s.moveit_ready = false;
                        s.ros2_control_ready = false;
                        s.ros_state = "OFFLINE".into();
                        s.joint_source = "rust_local".into();
                        s.last_message = "Disconnected (Standalone Rust mode)".into();
                    }
                }
                WorkerControl::Send(cmd) => {
                    if let Some((ref mut writer, _)) = stream_pair {
                        if let Ok(mut json) = serde_json::to_string(&cmd) {
                            json.push('\n');
                            if writer.write_all(json.as_bytes()).is_err() {
                                stream_pair = None;
                                mark_disconnected(&status, "ROS 2 socket write failed");
                            } else if let Ok(mut s) = status.lock() {
                                s.tx_messages += 1;
                            }
                        }
                    }
                }
            }
        }

        // 2. Establish TCP connection when desired.
        if want_connected && stream_pair.is_none() && Instant::now() >= next_retry {
            let parsed = target_addr.parse::<SocketAddr>();
            let connect_res = match parsed {
                Ok(sock) => TcpStream::connect_timeout(&sock, Duration::from_millis(350)),
                Err(_) => TcpStream::connect(&target_addr),
            };
            match connect_res {
                Ok(writer) => {
                    let _ = writer.set_nodelay(true);
                    let _ = writer.set_write_timeout(Some(Duration::from_millis(500)));
                    if let Ok(reader_sock) = writer.try_clone() {
                        let _ = reader_sock.set_read_timeout(Some(Duration::from_millis(25)));
                        stream_pair = Some((writer, BufReader::new(reader_sock)));
                        if let Ok(mut s) = status.lock() {
                            s.connected = true;
                            s.ros_state = "CONNECTED".into();
                            s.last_message = format!("Connected to ROS 2 bridge ({target_addr})");
                        }
                    }
                }
                Err(_) => {
                    next_retry = Instant::now() + Duration::from_secs(2);
                    if let Ok(mut s) = status.lock() {
                        s.connected = false;
                        s.ros_state = "WAITING_ROS2".into();
                        s.last_message =
                            format!("Waiting for WSL2 ROS 2 bridge on {target_addr}...");
                    }
                }
            }
        }

        // 3. Read incoming JSONL events without blocking long.
        if let Some((_, ref mut reader)) = stream_pair {
            line_buf.clear();
            match reader.read_line(&mut line_buf) {
                Ok(0) => {
                    stream_pair = None;
                    next_retry = Instant::now() + Duration::from_secs(2);
                    mark_disconnected(&status, "ROS 2 bridge closed connection");
                }
                Ok(_) => {
                    if let Ok(ev) = serde_json::from_str::<RosEvent>(line_buf.trim()) {
                        update_status_from_event(&status, &ev);
                        match ev {
                            // High-rate streaming telemetry goes into single-slot latest mailboxes
                            // so pausing `step()` on Alt-Tab NEVER overflows or replays stale frames.
                            RosEvent::JointState { joints, velocities, .. } => {
                                if let Ok(mut g) = latest_joints.lock() {
                                    *g = Some(LatestJointState { joints, velocities });
                                }
                            }
                            RosEvent::PlannedTrajectory { points, .. } => {
                                if let Ok(mut g) = latest_trajectory.lock() {
                                    *g = Some(points);
                                }
                            }
                            RosEvent::Pong { .. } => {}
                            // Discrete control events (Gripper, WorkpieceGrasp, TaskProgress, TaskDone, Status)
                            other => {
                                let _ = event_tx.try_send(other);
                            }
                        }
                    }
                }
                Err(e)
                    if e.kind() == std::io::ErrorKind::WouldBlock
                        || e.kind() == std::io::ErrorKind::TimedOut => {}
                Err(_) => {
                    stream_pair = None;
                    next_retry = Instant::now() + Duration::from_secs(2);
                    mark_disconnected(&status, "ROS 2 bridge connection lost");
                }
            }
        } else {
            thread::sleep(Duration::from_millis(30));
        }
    }
}

fn mark_disconnected(status: &Arc<Mutex<RosBridgeStatus>>, msg: &str) {
    if let Ok(mut s) = status.lock() {
        s.connected = false;
        s.moveit_ready = false;
        s.ros2_control_ready = false;
        s.ros_state = "OFFLINE".into();
        s.joint_source = "rust_local".into();
        s.last_message = msg.to_string();
    }
}

fn update_status_from_event(status: &Arc<Mutex<RosBridgeStatus>>, ev: &RosEvent) {
    if let Ok(mut s) = status.lock() {
        s.rx_messages += 1;
        match ev {
            RosEvent::JointState { source, .. } => {
                if !source.is_empty() {
                    s.joint_source = source.clone();
                }
            }
            RosEvent::Status {
                moveit_ready,
                ros2_control_ready,
                planner,
                state,
                message,
                obstacle_in_scene,
                last_plan_ms,
            } => {
                s.moveit_ready = *moveit_ready;
                s.ros2_control_ready = *ros2_control_ready;
                if !planner.is_empty() {
                    s.active_planner = planner.clone();
                }
                if !state.is_empty() {
                    s.ros_state = state.clone();
                }
                if !message.is_empty() {
                    s.last_message = message.clone();
                }
                s.obstacle_in_scene = *obstacle_in_scene;
                if *last_plan_ms > 0.0 {
                    s.last_plan_ms = *last_plan_ms;
                }
            }
            RosEvent::PlannedTrajectory { planner, .. } if !planner.is_empty() => {
                s.active_planner = planner.clone();
            }
            _ => {}
        }
    }
}
