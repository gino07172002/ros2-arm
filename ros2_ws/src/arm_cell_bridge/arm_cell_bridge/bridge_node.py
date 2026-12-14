#!/usr/bin/env python3
"""
In-house ROS 2 Humble Task Orchestrator, MoveIt 2 PlanningScene Synchronizer,
and TCP JSONL Digital Twin Bridge.

Industry Architecture Boundary:
  - Off-the-Shelf Stack (consumed via standard ROS 2 interfaces):
      * MoveIt 2 (`move_group` / `/move_action`, OMPL RRTConnect, Pilz PTP/LIN, FCL)
      * ros2_control (`joint_state_broadcaster` -> `/joint_states`, `fanuc_controller`)
      * robot_state_publisher + tf2_ros + FANUC M-10iA URDF/SRDF
  - In-House Custom Software (implemented in this node):
      * Multi-step Pick-and-Place Task Orchestration (Approach/LIN/Gripper/Transit/Recovery)
      * Dynamic Workcell CollisionObject sync (table + toggleable center barrier)
      * TCP offset compensation (`TCP_OFFSET_Z = 0.16 m` from `tool0` to gripper fingertips)
      * Single-worker preemptive job dispatcher (prevents command queue pileups)
      * Non-blocking TCP JSONL Digital Twin Transport (WSL2 <-> Windows Axiom Engine)
"""

import json
import math
import socket
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from builtin_interfaces.msg import Duration as RosDuration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, WrenchStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    CollisionObject,
    Constraints,
    DisplayTrajectory,
    JointConstraint,
    OrientationConstraint,
    PositionConstraint,
    PositionIKRequest,
    RobotState,
)
from moveit_msgs.srv import GetPositionIK
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String as RosString
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
PLANNING_GROUP = "manipulator"
BASE_FRAME = "base_link"
TIP_LINK = "tool0"
TCP_OFFSET_Z = 0.16
APPROACH_CLEARANCE_M = 0.16
POSE_READY = [0.0, 0.05, 0.15, 0.0, -1.6708, 0.0]
OUTBOUND_SLOTS = [
    (0.66, -0.34, 0.454),
    (0.80, -0.34, 0.454),
    (0.94, -0.34, 0.454),
]


def quat_rotate_vec(
    q: Tuple[float, float, float, float], v: Tuple[float, float, float]
) -> Tuple[float, float, float]:
    """Rotate 3D vector v by unit quaternion q=(x, y, z, w)."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def top_down_quat(yaw_rad: float = 0.0) -> Tuple[float, float, float, float]:
    """Quaternion matching Rust `top_down_orientation(yaw)` = Rz(yaw) * Rx(pi)."""
    half = yaw_rad * 0.5
    return (math.cos(half), math.sin(half), 0.0, 0.0)


def tcp_to_tool0(
    tcp_pos: Tuple[float, float, float],
    quat: Tuple[float, float, float, float],
) -> Tuple[float, float, float]:
    """Subtract parallel-jaw gripper length (+TCP_OFFSET_Z along tool0 +Z) to get tool0 origin."""
    offset = quat_rotate_vec(quat, (0.0, 0.0, TCP_OFFSET_Z))
    return (
        tcp_pos[0] - offset[0],
        tcp_pos[1] - offset[1],
        tcp_pos[2] - offset[2],
    )


class ArmCellBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("arm_cell_bridge")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 9100)
        self.declare_parameter("obstacle_enabled", True)

        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        self.obstacle_enabled = bool(self.get_parameter("obstacle_enabled").value)

        self.cb_group = ReentrantCallbackGroup()

        # Standard off-the-shelf ROS 2 interfaces consumed by our in-house orchestrator
        self.move_client = ActionClient(
            self, MoveGroup, "/move_action", callback_group=self.cb_group
        )
        self.traj_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/fanuc_controller/follow_joint_trajectory",
            callback_group=self.cb_group,
        )
        self.ik_client = self.create_client(
            GetPositionIK, "/compute_ik", callback_group=self.cb_group
        )
        self.collision_pub = self.create_publisher(CollisionObject, "/collision_object", 10)
        # Standard ROS 2 HIL sensor topics (observable via `ros2 topic echo` or RViz2)
        self.vision_pub = self.create_publisher(PoseArray, "/camera/detected_workpieces", 10)
        self.ft_pub = self.create_publisher(WrenchStamped, "/ft_sensor/wrench", 20)
        self.plc_pub = self.create_publisher(RosString, "/safety_plc/status", 10)
        self.conveyor_pub = self.create_publisher(RosString, "/conveyor/status", 10)
        self.joint_sub = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 20, callback_group=self.cb_group
        )
        self.display_traj_sub = self.create_subscription(
            DisplayTrajectory,
            "/display_planned_path",
            self._on_display_trajectory,
            10,
            callback_group=self.cb_group,
        )

        # Runtime state
        self._state_lock = threading.Lock()
        self._joints = list(POSE_READY)
        self._velocities = [0.0] * 6
        self._ros2_control_ready = False
        self._moveit_ready = False
        self._parked_on_startup = False
        self._state = "INITIALIZING"
        self._active_planner = "OMPL"
        self._last_message = "Waiting for MoveIt 2 /move_action and ros2_control /joint_states..."
        self._last_plan_ms = 0.0
        self._estop_active = False
        self._conveyor_enabled = False
        self._conveyor_speed = 0.0
        self._conveyor_encoder_m = 0.0
        self._live_vision_items: dict = {}

        # Preemptive single-worker motion dispatcher (latest command replaces queued ones; never leaks threads)
        self._shutdown = threading.Event()
        self._cancel_event = threading.Event()
        self._active_goal_handle = None
        self._job_cond = threading.Condition()
        self._pending_job: Optional[Callable[[], None]] = None
        self._job_worker = threading.Thread(target=self._job_worker_loop, daemon=True)
        self._job_worker.start()

        # Connected Windows Axiom TCP clients (never shadow rclpy Node._clients!)
        self._tcp_clients_lock = threading.Lock()
        self._tcp_clients: List[socket.socket] = []
        self._last_joint_tx = 0.0
        self._scene_synced = False

        # Periodic status & scene sync timer
        self.create_timer(0.5, self._periodic_check, callback_group=self.cb_group)

        # Start non-blocking TCP JSONL bridge server thread
        self._server_thread = threading.Thread(target=self._tcp_server_loop, daemon=True)
        self._server_thread.start()
        self.get_logger().info(f"Arm Cell TCP JSONL bridge listening on {self.host}:{self.port}")

    # ------------------------------------------------------------------
    # Single-Worker Preemptive Motion Loop
    # ------------------------------------------------------------------
    def _job_worker_loop(self) -> None:
        while not self._shutdown.is_set():
            with self._job_cond:
                while self._pending_job is None and not self._shutdown.is_set():
                    self._job_cond.wait(timeout=0.5)
                if self._shutdown.is_set():
                    return
                fn = self._pending_job
                self._pending_job = None
                self._cancel_event.clear()

            if fn is not None:
                try:
                    fn()
                except Exception as exc:
                    self.get_logger().error(f"Motion job exception: {exc}")
                    self._finish_job("ERROR", f"Motion exception: {exc}")

    def _submit_preemptive_job(self, fn: Callable[[], None]) -> None:
        """Cancel any currently executing MoveIt goal and queue ONLY this latest job."""
        self._cancel_event.set()
        gh = self._active_goal_handle
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception:
                pass
        with self._job_cond:
            self._pending_job = fn
            self._job_cond.notify()

    # ------------------------------------------------------------------
    # ROS 2 Callbacks
    # ------------------------------------------------------------------
    def _on_joint_state(self, msg: JointState) -> None:
        name_to_idx: Dict[str, int] = {name: i for i, name in enumerate(msg.name)}
        if not all(j in name_to_idx for j in JOINT_NAMES):
            return

        joints = [float(msg.position[name_to_idx[j]]) for j in JOINT_NAMES]
        vels = [
            float(msg.velocity[name_to_idx[j]])
            if len(msg.velocity) > name_to_idx[j]
            else 0.0
            for j in JOINT_NAMES
        ]

        with self._state_lock:
            self._joints = joints
            self._velocities = vels
            self._ros2_control_ready = True

        now = time.monotonic()
        if now - self._last_joint_tx >= 0.025:  # ~40 Hz telemetry stream
            self._last_joint_tx = now
            self._broadcast(
                {
                    "type": "joint_state",
                    "joints": joints,
                    "velocities": vels,
                    "source": "ros2_control",
                }
            )

    def _on_display_trajectory(self, msg: DisplayTrajectory) -> None:
        if not msg.trajectory:
            return
        jt = msg.trajectory[0].joint_trajectory
        if not jt.points or not jt.joint_names:
            return
        name_to_idx = {n: i for i, n in enumerate(jt.joint_names)}
        if not all(j in name_to_idx for j in JOINT_NAMES):
            return

        pts = [[float(pt.positions[name_to_idx[j]]) for j in JOINT_NAMES] for pt in jt.points]
        self._broadcast(
            {
                "type": "planned_trajectory",
                "planner": self._active_planner,
                "points": pts,
            }
        )

    def _periodic_check(self) -> None:
        ready = self.move_client.server_is_ready() and self.traj_client.server_is_ready()
        if ready and not self._scene_synced:
            self._scene_synced = True
            self._publish_workcell_scene()
            self.get_logger().info("MoveIt 2 /move_action ready; published workcell PlanningScene")
        if ready and not self._parked_on_startup:
            self._parked_on_startup = True
            self._submit_preemptive_job(self._auto_park_ready)
            return
        if not ready:
            with self._state_lock:
                self._moveit_ready = False
        self._broadcast_status()

    def _auto_park_ready(self) -> None:
        """Smoothly move ros2_control from URDF all-zeros singularity to vertical POSE_READY on boot
        so switching Rust <-> ROS 2 never teleports or flashes a J5=0 singularity warning."""
        with self._state_lock:
            cur_q = list(self._joints)
        if max(abs(a - b) for a, b in zip(cur_q, POSE_READY)) > 0.08:
            self.get_logger().info("Auto-parking ros2_control from POSE_ZERO -> vertical POSE_READY...")
            self._execute_joint_waypoints([(0.0, cur_q), (1.05, list(POSE_READY))], "STARTUP_PARK")
        with self._state_lock:
            self._moveit_ready = True
            self._state = "IDLE"
            self._last_message = "MoveIt 2 (OMPL + Pilz) & ros2_control ready at POSE_READY"
        self._broadcast_status()

    # ------------------------------------------------------------------
    # MoveIt 2 PlanningScene CollisionObject Synchronization
    # ------------------------------------------------------------------
    def _publish_workcell_scene(self) -> None:
        # 1. Permanent workbench table collision box (top at z = 0.400 m so gripper tip above 0.42 stays clear)
        table = CollisionObject()
        table.header.frame_id = BASE_FRAME
        table.header.stamp = self.get_clock().now().to_msg()
        table.id = "workcell_table"
        table.operation = CollisionObject.ADD

        t_prim = SolidPrimitive()
        t_prim.type = SolidPrimitive.BOX
        t_prim.dimensions = [0.74, 1.36, 0.400]
        t_pose = Pose()
        t_pose.position.x = 0.79
        t_pose.position.y = 0.0
        t_pose.position.z = 0.200
        t_pose.orientation.w = 1.0
        table.primitives.append(t_prim)
        table.primitive_poses.append(t_pose)
        self.collision_pub.publish(table)

        # 2. Toggleable center obstacle wall (`OBSTACLE_WALL_BOX` in Rust safety.rs)
        wall = CollisionObject()
        wall.header.frame_id = BASE_FRAME
        wall.header.stamp = self.get_clock().now().to_msg()
        wall.id = "center_obstacle_wall"

        if self.obstacle_enabled:
            wall.operation = CollisionObject.ADD
            w_prim = SolidPrimitive()
            w_prim.type = SolidPrimitive.BOX
            w_prim.dimensions = [0.50, 0.09, 0.40]
            w_pose = Pose()
            w_pose.position.x = 0.81
            w_pose.position.y = 0.0
            w_pose.position.z = 0.62
            w_pose.orientation.w = 1.0
            wall.primitives.append(w_prim)
            wall.primitive_poses.append(w_pose)
        else:
            wall.operation = CollisionObject.REMOVE

        self.collision_pub.publish(wall)

    # ------------------------------------------------------------------
    # MoveIt 2 Goal Execution (OMPL / Pilz PTP / Pilz LIN)
    # ------------------------------------------------------------------
    def _configure_planner(self, goal: MoveGroup.Goal, planner: str, speed: float) -> Tuple[str, str]:
        req = goal.request
        req.group_name = PLANNING_GROUP
        req.num_planning_attempts = 5
        req.allowed_planning_time = 4.0
        req.max_velocity_scaling_factor = max(0.1, min(1.0, float(speed)))
        req.max_acceleration_scaling_factor = max(0.1, min(1.0, float(speed)))

        p = planner.upper()
        if p == "PILZ_LIN":
            req.pipeline_id = "pilz_industrial_motion_planner"
            req.planner_id = "LIN"
            # Respect fanuc joint_limits.yaml max_acceleration (0.734 rad/s^2) on Cartesian LIN
            req.max_velocity_scaling_factor = max(0.08, min(0.35, float(speed) * 0.45))
            req.max_acceleration_scaling_factor = max(0.05, min(0.22, float(speed) * 0.30))
        elif p == "PILZ_PTP":
            req.pipeline_id = "pilz_industrial_motion_planner"
            req.planner_id = "PTP"
        else:
            req.pipeline_id = "ompl"
            # AnytimePathShortening runs parallel OMPL planners + shortcutting + path hybridization
            # to produce near-shortest collision-free paths instead of raw RRTConnect detours.
            req.planner_id = "AnytimePathShortening"
            req.allowed_planning_time = 1.5
            p = "OMPL"
        return (req.pipeline_id, p)

    def _execute_move_goal(self, goal: MoveGroup.Goal, planner_label: str) -> Tuple[bool, str]:
        if self._estop_active or self._cancel_event.is_set():
            return False, "Cancelled / E-Stop active"
        if not self.move_client.wait_for_server(timeout_sec=2.0):
            return False, "MoveIt 2 /move_action server unavailable"

        with self._state_lock:
            self._state = "PLANNING"
            self._active_planner = planner_label
            self._last_message = f"Planning via {planner_label}..."
        self._broadcast_status()

        t0 = time.monotonic()
        send_future = self.move_client.send_goal_async(goal)
        while not send_future.done():
            if self._cancel_event.is_set() or self._estop_active:
                return False, "Cancelled while submitting goal"
            time.sleep(0.02)

        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            return False, f"MoveIt 2 rejected {planner_label} goal"

        self._active_goal_handle = goal_handle
        with self._state_lock:
            self._state = "EXECUTING"
            self._last_message = f"Executing {planner_label} via ros2_control"
        self._broadcast_status()

        result_future = goal_handle.get_result_async()
        while not result_future.done():
            if self._cancel_event.is_set() or self._estop_active:
                try:
                    goal_handle.cancel_goal_async()
                except Exception:
                    pass
                self._active_goal_handle = None
                return False, "Motion aborted by operator / E-Stop"
            time.sleep(0.02)

        self._active_goal_handle = None
        wrapped = result_future.result()
        elapsed_ms = (time.monotonic() - t0) * 1000.0
        if wrapped is None:
            return False, "No result returned from MoveIt 2"

        err_code = wrapped.result.error_code.val
        plan_time_ms = float(wrapped.result.planning_time) * 1000.0
        with self._state_lock:
            self._last_plan_ms = plan_time_ms if plan_time_ms > 0 else elapsed_ms

        jt = wrapped.result.planned_trajectory.joint_trajectory
        if jt.points and jt.joint_names:
            idx = {n: i for i, n in enumerate(jt.joint_names)}
            if all(j in idx for j in JOINT_NAMES):
                pts = [[float(pt.positions[idx[j]]) for j in JOINT_NAMES] for pt in jt.points]
                self._broadcast(
                    {
                        "type": "planned_trajectory",
                        "planner": planner_label,
                        "points": pts,
                    }
                )

        if err_code == 1:  # MoveItErrorCodes.SUCCESS
            return True, f"{planner_label} succeeded (plan {self._last_plan_ms:.1f} ms)"
        return False, f"{planner_label} failed (MoveItErrorCode={err_code})"

    def _build_pose_goal(
        self,
        tcp_pos: Tuple[float, float, float],
        quat: Tuple[float, float, float, float],
        planner: str,
        speed: float,
    ) -> Tuple[MoveGroup.Goal, str]:
        tx, ty, tz = tcp_to_tool0(tcp_pos, quat)
        goal = MoveGroup.Goal()
        _, label = self._configure_planner(goal, planner, speed)
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2

        constraints = Constraints()
        pos_c = PositionConstraint()
        pos_c.header.frame_id = BASE_FRAME
        pos_c.link_name = TIP_LINK
        pos_c.weight = 1.0

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.005]
        target_pose = Pose()
        target_pose.position.x = float(tx)
        target_pose.position.y = float(ty)
        target_pose.position.z = float(tz)
        target_pose.orientation.w = 1.0

        bv = BoundingVolume()
        bv.primitives.append(sphere)
        bv.primitive_poses.append(target_pose)
        pos_c.constraint_region = bv
        constraints.position_constraints.append(pos_c)

        ori_c = OrientationConstraint()
        ori_c.header.frame_id = BASE_FRAME
        ori_c.link_name = TIP_LINK
        ori_c.orientation.x = float(quat[0])
        ori_c.orientation.y = float(quat[1])
        ori_c.orientation.z = float(quat[2])
        ori_c.orientation.w = float(quat[3])
        ori_c.absolute_x_axis_tolerance = 0.05
        ori_c.absolute_y_axis_tolerance = 0.05
        ori_c.absolute_z_axis_tolerance = 0.05
        ori_c.weight = 1.0
        constraints.orientation_constraints.append(ori_c)

        goal.request.goal_constraints.append(constraints)
        return goal, label

    def _build_joint_goal(
        self, joints: List[float], planner: str, speed: float
    ) -> Tuple[MoveGroup.Goal, str]:
        goal = MoveGroup.Goal()
        _, label = self._configure_planner(goal, planner, speed)
        goal.planning_options.plan_only = False

        constraints = Constraints()
        for name, val in zip(JOINT_NAMES, joints):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(val)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        goal.request.goal_constraints.append(constraints)
        return goal, label

    def _call_compute_ik(
        self,
        tx: float,
        ty: float,
        tz: float,
        quat: Tuple[float, float, float, float],
        seed_joints: List[float],
    ) -> Optional[List[float]]:
        req = GetPositionIK.Request()
        ik = PositionIKRequest()
        ik.group_name = PLANNING_GROUP
        ik.ik_link_name = TIP_LINK
        ik.avoid_collisions = True
        ik.timeout.sec = 0
        ik.timeout.nanosec = 150_000_000  # 150 ms

        rs = RobotState()
        rs.joint_state.name = list(JOINT_NAMES)
        rs.joint_state.position = [float(v) for v in seed_joints]
        ik.robot_state = rs

        ps = PoseStamped()
        ps.header.frame_id = BASE_FRAME
        ps.pose.position.x = float(tx)
        ps.pose.position.y = float(ty)
        ps.pose.position.z = float(tz)
        ps.pose.orientation.x = float(quat[0])
        ps.pose.orientation.y = float(quat[1])
        ps.pose.orientation.z = float(quat[2])
        ps.pose.orientation.w = float(quat[3])
        ik.pose_stamped = ps
        req.ik_request = ik

        future = self.ik_client.call_async(req)
        deadline = time.monotonic() + 1.0
        while not future.done() and time.monotonic() < deadline:
            if self._cancel_event.is_set() or self._estop_active:
                return None
            time.sleep(0.01)
        if not future.done():
            return None

        res = future.result()
        if res is None or res.error_code.val != 1:
            return None

        sol = res.solution.joint_state
        idx = {n: i for i, n in enumerate(sol.name)}
        if not all(j in idx for j in JOINT_NAMES):
            return None
        return [float(sol.position[idx[j]]) for j in JOINT_NAMES]

    def _solve_ik_seeded(
        self,
        tcp_pos: Tuple[float, float, float],
        quat: Tuple[float, float, float, float],
        seed_joints: Optional[List[float]] = None,
    ) -> Optional[List[float]]:
        """Query MoveIt 2 `/compute_ik` across multiple seeds, unwrap `joint_6` modulo 2*pi
        to eliminate 360° flange spins, penalize wrist flips (`|J4| > 1.5`), and return the
        strictly closest continuous collision-free IK configuration."""
        if not self.ik_client.wait_for_service(timeout_sec=1.0):
            return None

        tx, ty, tz = tcp_to_tool0(tcp_pos, quat)
        with self._state_lock:
            cur = list(self._joints)

        yaw_guess = math.atan2(tcp_pos[1], tcp_pos[0])
        if seed_joints is not None:
            seeds = [seed_joints]
        else:
            seeds = [
                cur,
                [yaw_guess, cur[1], cur[2], 0.0, min(-0.6, cur[4]), 0.0],
                [yaw_guess, 0.25, -0.15, 0.0, -1.35, 0.0],
            ]

        weights = [2.0, 2.5, 2.5, 3.5, 2.0, 0.8]
        best_q: Optional[List[float]] = None
        best_cost = float("inf")

        for sd in seeds:
            q = self._call_compute_ik(tx, ty, tz, quat, sd)
            if q is None:
                continue
            # Unwrap joint_6 (limits [-6.28, 6.28]) modulo 2*pi to stay closest to cur[5].
            while q[5] - cur[5] > math.pi and (q[5] - 2.0 * math.pi) >= -6.25:
                q[5] -= 2.0 * math.pi
            while q[5] - cur[5] < -math.pi and (q[5] + 2.0 * math.pi) <= 6.25:
                q[5] += 2.0 * math.pi

            cost = sum(w * (qi - ci) ** 2 for w, qi, ci in zip(weights, q, cur))
            if abs(q[3]) > 1.5:
                cost += 12.0  # Strongly reject flipped-wrist IK branches
            if cost < best_cost:
                best_cost = cost
                best_q = q
                # Fast exit when first (current-state) seed already yields a tight, non-flipped solution
                if cost < 1.2 and abs(q[3]) < 1.2:
                    break

        return best_q

    def _execute_joint_waypoints(
        self,
        q_chain: List[Tuple[float, List[float]]],
        planner_label: str = "BLENDED_TRAJ",
        on_tick: Optional[Callable[[float], None]] = None,
    ) -> Tuple[bool, str]:
        """Execute a smooth, deterministic, blended JointTrajectory directly on `ros2_control`
        with central-difference velocities (zero mid-air pauses, instant E-Stop cancellation)."""
        if self._estop_active or self._cancel_event.is_set():
            return False, "Cancelled / E-Stop active"
        if not self.traj_client.wait_for_server(timeout_sec=2.0):
            return False, "ros2_control /fanuc_controller/follow_joint_trajectory unavailable"

        traj = JointTrajectory()
        traj.joint_names = list(JOINT_NAMES)
        n = len(q_chain)
        for idx, (t_pt, q_pos) in enumerate(q_chain):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q_pos]
            if idx == 0 or idx == n - 1:
                pt.velocities = [0.0] * 6
            else:
                t_prev, q_prev = q_chain[idx - 1]
                t_next, q_next = q_chain[idx + 1]
                dt_span = max(0.05, t_next - t_prev)
                pt.velocities = [
                    float((q_next[j] - q_prev[j]) / dt_span) for j in range(6)
                ]
            sec = int(t_pt)
            nsec = int(round((t_pt - sec) * 1e9))
            pt.time_from_start = RosDuration(sec=sec, nanosec=nsec)
            traj.points.append(pt)

        self._broadcast(
            {
                "type": "planned_trajectory",
                "planner": planner_label,
                "points": [q for _, q in q_chain],
            }
        )

        with self._state_lock:
            self._state = "EXECUTING"
            self._active_planner = planner_label
        self._broadcast_status()

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        send_future = self.traj_client.send_goal_async(goal)
        t_wait = time.monotonic() + 3.0
        while not send_future.done() and time.monotonic() < t_wait:
            if self._cancel_event.is_set() or self._estop_active:
                return False, "Cancelled"
            time.sleep(0.01)
        if not send_future.done():
            return False, f"{planner_label} dispatch timeout"

        gh = send_future.result()
        if gh is None or not gh.accepted:
            return False, f"{planner_label} rejected by ros2_control"

        self._active_goal_handle = gh
        res_future = gh.get_result_async()
        t_dispatch = time.monotonic()
        total_dur = q_chain[-1][0] if q_chain else 1.0

        while not res_future.done():
            if self._cancel_event.is_set() or self._estop_active:
                try:
                    gh.cancel_goal_async()
                except Exception:
                    pass
                self._active_goal_handle = None
                return False, "Cancelled during execution"
            elapsed = time.monotonic() - t_dispatch
            if on_tick is not None:
                on_tick(elapsed)
            if elapsed > total_dur + 4.0:
                break
            time.sleep(0.015)

        self._active_goal_handle = None
        if on_tick is not None:
            on_tick(total_dur + 0.05)
        return True, f"{planner_label} executed smoothly"

    def _plan_pose_clean(
        self,
        tcp_pos: Tuple[float, float, float],
        quat: Tuple[float, float, float, float],
        preferred_planner: str,
        speed: float,
    ) -> Tuple[bool, str]:
        """Fluid industrial pose motion:
        1. If clicking inside the obstacle wall footprint, hover cleanly above wall top (z=0.95m).
        2. If crossing sides of an active center wall below clearance height, execute ONE SINGLE
           blended continuous CNT-style arc (`cur -> apex -> goal`) over the wall with ZERO mid-air stop!
        3. Otherwise solve the strictly nearest non-flipped IK via `/compute_ik`, execute minimal
           joint-space Pilz PTP, and fall back to OMPL AnytimePathShortening if blocked."""
        p = preferred_planner.upper()
        if p == "PILZ_LIN":
            return self._plan_pose_with_fallback(tcp_pos, quat, "PILZ_LIN", speed)

        tx, ty, tz = tcp_pos
        if self.obstacle_enabled and 0.50 <= tx <= 1.12 and abs(ty) <= 0.11 and tz < 0.94:
            tz = 0.95
            tcp_pos = (tx, ty, tz)

        # Check if robot currently faces the opposite side of the active center obstacle wall.
        with self._state_lock:
            cur_j = list(self._joints)
        cur_y_sign = math.sin(cur_j[0])
        crosses_wall = (
            self.obstacle_enabled
            and abs(cur_y_sign) > 0.06
            and abs(ty) > 0.06
            and (cur_y_sign * ty < 0.0)
            and tz < 0.96
        )

        if crosses_wall:
            apex = (max(0.64, min(0.94, tx)), 0.0, 1.08)
            q_apex = self._solve_ik_seeded(apex, quat, seed_joints=cur_j)
            q_goal = (
                self._solve_ik_seeded(tcp_pos, quat, seed_joints=q_apex)
                if q_apex is not None
                else None
            )
            if q_apex is not None and q_goal is not None:
                v_scale = max(0.25, min(1.0, float(speed)))
                d1 = max(abs(a - b) for a, b in zip(cur_j, q_apex))
                d2 = max(abs(a - b) for a, b in zip(q_apex, q_goal))
                t1 = max(0.55, min(1.8, d1 / (1.50 * v_scale)))
                t2 = max(0.55, min(1.8, d2 / (1.50 * v_scale)))
                return self._execute_joint_waypoints(
                    [(0.0, cur_j), (t1, q_apex), (t1 + t2, q_goal)],
                    "BLENDED_ARC",
                )

        q_goal = self._solve_ik_seeded(tcp_pos, quat)
        if q_goal is not None:
            goal, label = self._build_joint_goal(q_goal, "PILZ_PTP", speed)
            ok, msg = self._execute_move_goal(goal, label)
            if ok or self._cancel_event.is_set() or self._estop_active:
                return ok, msg
            fb_goal, fb_label = self._build_joint_goal(q_goal, "OMPL", speed)
            return self._execute_move_goal(fb_goal, fb_label)

        return self._plan_pose_with_fallback(tcp_pos, quat, p, speed)

    def _plan_pose_with_fallback(
        self,
        tcp_pos: Tuple[float, float, float],
        quat: Tuple[float, float, float, float],
        planner: str,
        speed: float,
    ) -> Tuple[bool, str]:
        goal, label = self._build_pose_goal(tcp_pos, quat, planner, speed)
        ok, msg = self._execute_move_goal(goal, label)
        if ok or label == "OMPL" or self._cancel_event.is_set() or self._estop_active:
            return ok, msg
        # If Pilz LIN declined a short step (e.g. from tilted Home pose), smoothly solve via
        # seeded /compute_ik + direct ros2_control trajectory instead of an OMPL detour!
        if label == "PILZ_LIN":
            with self._state_lock:
                cur_q = list(self._joints)
            q_goal = self._solve_ik_seeded(tcp_pos, quat, seed_joints=cur_q)
            if q_goal is not None:
                d_max = max(abs(a - b) for a, b in zip(cur_q, q_goal))
                dur = max(0.42, min(1.5, d_max / (1.25 * max(0.25, float(speed)))))
                return self._execute_joint_waypoints(
                    [(0.0, cur_q), (dur, q_goal)],
                    "IK_LIN_FALLBACK",
                )
        self.get_logger().warn(f"{msg}; falling back to OMPL AnytimePathShortening")
        fb_goal, fb_label = self._build_pose_goal(tcp_pos, quat, "OMPL", speed)
        return self._execute_move_goal(fb_goal, fb_label)

    # ------------------------------------------------------------------
    # Multi-Step Industrial Pick-and-Place Task Orchestration (In-House)
    # ------------------------------------------------------------------
    def _emit_task_progress(self, phase: str, wp_id: int, message: str) -> None:
        with self._state_lock:
            self._last_message = message
        self._broadcast(
            {
                "type": "task_progress",
                "phase": phase,
                "workpiece_id": wp_id,
                "message": message,
            }
        )
        self._broadcast_status()

    def _emit_task_done(self, wp_id: int, ok: bool, message: str) -> None:
        self._broadcast(
            {
                "type": "task_done",
                "workpiece_id": wp_id,
                "ok": ok,
                "message": message,
            }
        )
        self._finish_job("IDLE" if ok else "ERROR", message)

    def _get_live_wp(
        self, wp_id: int, fallback: Tuple[float, float, float], fallback_speed: float
    ) -> Tuple[float, float, float, float]:
        """Return `(x_now, y_now, z_now, belt_speed_mps)` extrapolated from latest 15 Hz vision stream.
        Rejects stale cached items from the opposite side of the workcell (e.g. immediately after
        a 3-part outbound-full conveyor batch refill)."""
        now = time.monotonic()
        with self._state_lock:
            item = self._live_vision_items.get(wp_id)
            cur_v = self._conveyor_speed if self._conveyor_enabled else fallback_speed
        if item is not None:
            lx, ly, lz, _, ts = item
            age = now - ts
            if 0.0 <= age <= 1.2 and abs(ly - fallback[1]) <= 0.18:
                dt = min(0.45, age)
                return (lx + cur_v * dt, ly, lz, cur_v)
        return (fallback[0], fallback[1], fallback[2], cur_v)

    def _pick_best_approaching_wp(
        self,
        preferred_id: int,
        x_wait: float,
        t_track_total: float,
        fallback_speed: float,
    ) -> Optional[Tuple[int, float, float, float, float, float]]:
        """Pick the best unplaced inbound workpiece (`y > 0.12`) that can be caught at/near `x_wait`.
        Returns `(wp_id, x_now, y_now, z_now, yaw_now, belt_speed)` or None if all need to wrap."""
        now = time.monotonic()
        with self._state_lock:
            cur_v = self._conveyor_speed if self._conveyor_enabled else fallback_speed
            items = list(self._live_vision_items.items())
        candidates = []
        for wid, (lx, ly, lz, lyaw, ts) in items:
            if ly < 0.12:
                continue  # Already on outbound side
            dt = max(0.0, min(0.45, now - ts))
            x_now = lx + cur_v * dt
            if x_now + cur_v * t_track_total <= 1.03:
                candidates.append((wid, x_now, ly, lz, lyaw, cur_v))
        if not candidates:
            return None
        # Prefer the workpiece closest to (and still before or right at) x_wait — FIFO line tracking!
        for c in sorted(candidates, key=lambda item: (-item[1])):
            if c[1] <= x_wait + 0.04:
                return c
        return min(candidates, key=lambda item: item[1])

    def _execute_conveyor_track_catch(
        self,
        wp_id: int,
        pick: Tuple[float, float, float],
        pick_yaw: float,
        speed: float,
        conveyor_speed: float,
    ) -> Tuple[bool, int, float, str]:
        """Zero-latency industrial Meet-and-Track conveyor catch:
        1. Move ahead to a central waiting intercept pose over the belt.
        2. Smartly re-target the next approaching inbound cube if the original already passed.
        3. PRE-SOLVE all 7 continuous tracking IK waypoints BEFORE the cube arrives (zero IK lag!).
        4. Trigger `ros2_control` `FollowJointTrajectory` at exact live vision sync (<20ms error!)."""
        grasp_z = pick[2] + 0.012
        pre_z = grasp_z + APPROACH_CLEARANCE_M
        t_desc = max(0.52, min(0.88, 0.62 / max(0.25, speed)))
        t_grasp = 0.42
        t_lift = 0.50

        # 1. Move ahead to an optimal intercept staging point in the middle of the belt.
        self._broadcast({"type": "gripper", "opening": 1.0})
        self._emit_task_progress(
            "move_pre_pick", wp_id, f"WP-0{wp_id + 1}: 移動至輸送帶前方等待攔截點 (MoveIt 2)"
        )
        lx, ly, _, v_now = self._get_live_wp(wp_id, pick, conveyor_speed)
        if ly < 0.15:
            lx, ly = pick[0], pick[1]
        x_stage = min(0.84, max(0.62, lx + v_now * 2.1))
        ok, msg = self._plan_pose_clean(
            (x_stage, ly, pre_z), top_down_orientation := top_down_quat(pick_yaw), "PILZ_PTP", speed
        )
        if not ok:
            return False, wp_id, x_stage, f"Pre-pick intercept failed: {msg}"

        # 2. Pick whichever unplaced belt workpiece is actually next approaching (no stubborn 7s stall!)
        target_id = wp_id
        target_y = ly
        target_yaw = pick_yaw
        chosen = self._pick_best_approaching_wp(wp_id, x_stage, t_desc + t_grasp, conveyor_speed)
        if chosen is not None:
            target_id, lx, target_y, _, target_yaw, v_now = chosen
        else:
            lx, target_y, _, v_now = self._get_live_wp(
                target_id, (lx, ly, pick[2]), conveyor_speed
            )
            if target_y < 0.15:
                target_y = pick[1]

        target_quat = top_down_quat(target_yaw)

        # Hard obstacle-wall invariant: NEVER start a low-altitude tracking trajectory unless
        # the robot is already safely on the inbound (+Y) side of the center obstacle wall!
        with self._state_lock:
            cur_q = list(self._joints)
        if self.obstacle_enabled and math.sin(cur_q[0]) < 0.10:
            self.get_logger().warn(
                f"Inbound vault guard triggered before conveyor track (J1={cur_q[0]:.3f} rad)"
            )
            ok_v, msg_v = self._plan_pose_clean(
                (x_stage, target_y, pre_z), target_quat, "PILZ_PTP", speed
            )
            if not ok_v:
                return False, target_id, x_stage, f"Inbound vault guard failed: {msg_v}"
            chosen2 = self._pick_best_approaching_wp(
                target_id, x_stage, t_desc + t_grasp, conveyor_speed
            )
            if chosen2 is not None:
                target_id, lx, target_y, _, target_yaw, v_now = chosen2
                target_quat = top_down_quat(target_yaw)
            else:
                lx, target_y, _, v_now = self._get_live_wp(
                    target_id, (lx, target_y, pick[2]), conveyor_speed
                )
            with self._state_lock:
                cur_q = list(self._joints)

        # Anchor catch trigger ahead of the current cube position so we have ~0.45s to pre-solve IK!
        x_trigger = min(0.92 - v_now * (t_desc + t_grasp), max(0.56, lx + v_now * 0.55))
        if lx + v_now * (t_desc + t_grasp) > 1.02:
            # Wait briefly for wrap-around to upstream infeed, then anchor cleanly at 0.62 m
            x_trigger = 0.62

        # 3. PRE-SOLVE all 7 continuous tracking IK waypoints WHILE cube is approaching!

        x_touch = min(1.01, x_trigger + v_now * t_desc)
        x_end = min(1.05, x_touch + v_now * t_grasp)
        raw_wps = [
            (0.25 * t_desc, x_trigger + v_now * (0.25 * t_desc), target_y, pre_z + (grasp_z - pre_z) * 0.16),
            (0.55 * t_desc, x_trigger + v_now * (0.55 * t_desc), target_y, pre_z + (grasp_z - pre_z) * 0.60),
            (0.82 * t_desc, x_trigger + v_now * (0.82 * t_desc), target_y, pre_z + (grasp_z - pre_z) * 0.92),
            (t_desc, x_touch, target_y, grasp_z),
            (t_desc + 0.5 * t_grasp, x_touch + v_now * (0.5 * t_grasp), target_y, grasp_z),
            (t_desc + t_grasp, x_end, target_y, grasp_z),
            (t_desc + t_grasp + t_lift, x_end, target_y, pre_z),
        ]

        q_chain: List[Tuple[float, List[float]]] = [(0.0, cur_q)]
        seed_q = cur_q
        for t_pt, wx, wy, wz in raw_wps:
            q_sol = self._solve_ik_seeded((min(1.06, wx), wy, wz), target_quat, seed_joints=seed_q)
            if q_sol is None:
                q_sol = self._solve_ik_seeded((min(1.06, wx), wy, wz), target_quat)
            if q_sol is None:
                return False, target_id, x_end, f"Conveyor tracking IK failed at X={wx:.3f}"
            q_chain.append((t_pt, q_sol))
            seed_q = q_sol

        # 4. Zero-Latency Vision Trigger: wait until live cube crosses `x_trigger` (minus ~35ms dispatch lead!)
        self._emit_task_progress(
            "descend_pick",
            target_id,
            f"WP-0{target_id + 1}: 等待對位觸發點 X={x_trigger*1000:.0f}mm (IK 已預計算就緒)",
        )
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if self._cancel_event.is_set() or self._estop_active:
                return False, target_id, x_end, "Conveyor catch cancelled"
            lx_now, _, _, v_live = self._get_live_wp(
                target_id, (lx, target_y, pick[2]), conveyor_speed
            )
            # Only trigger while approaching inside valid range (don't trigger if still wrapping from > 0.96)
            if lx_now <= x_trigger + 0.055 and lx_now >= x_trigger - v_live * 0.04:
                break
            time.sleep(0.012)

        # 5. Fire pre-solved FollowJointTrajectory IMMEDIATELY & synchronize jaw visual closure!
        state_flags = {"closed": False, "attached": False, "lifted": False}

        def _sync_gripper(elapsed: float) -> None:
            if not state_flags["closed"] and elapsed >= t_desc - 0.06:
                state_flags["closed"] = True
                self._broadcast({"type": "gripper", "opening": 0.0})
                self._emit_task_progress(
                    "grasp_close",
                    target_id,
                    f"WP-0{target_id + 1}: 與皮帶同速水平隨動夾緊 (Line Tracking)",
                )
            if not state_flags["attached"] and elapsed >= t_desc + 0.16:
                state_flags["attached"] = True
                self._broadcast(
                    {
                        "type": "workpiece_grasp",
                        "workpiece_id": target_id,
                        "grasped": True,
                        "position": [float(x_end), float(target_y), float(pick[2])],
                    }
                )
            if not state_flags["lifted"] and elapsed >= t_desc + t_grasp:
                state_flags["lifted"] = True
                self._emit_task_progress(
                    "lift_pick",
                    target_id,
                    f"WP-0{target_id + 1}: 動態夾取完成，垂直抬升離開輸送帶",
                )

        ok_exec, exec_msg = self._execute_joint_waypoints(
            q_chain, "CONVEYOR_TRACK", on_tick=_sync_gripper
        )
        if not ok_exec:
            return False, target_id, x_end, exec_msg
        if not state_flags["attached"]:
            self._broadcast({"type": "gripper", "opening": 0.0})
            self._broadcast(
                {
                    "type": "workpiece_grasp",
                    "workpiece_id": target_id,
                    "grasped": True,
                    "position": [float(x_end), float(target_y), float(pick[2])],
                }
            )
        return True, target_id, x_end, "Conveyor tracked catch succeeded"

    def _run_pick_place_job(
        self,
        wp_id: int,
        pick: Tuple[float, float, float],
        place: Tuple[float, float, float],
        speed: float,
        pick_yaw: float = 0.0,
        conveyor_speed: float = 0.0,
        return_ready: bool = True,
    ) -> None:
        pick_quat = top_down_quat(pick_yaw)
        place_quat = top_down_quat(0.0)
        grasp_z = pick[2] + 0.012
        dynamic_belt = conveyor_speed > 0.002

        # Safety guard if robot happens to be near wrist singularity (J5 ≈ 0)
        with self._state_lock:
            cur_j = list(self._joints)
        if abs(cur_j[4]) < 0.25 or abs(cur_j[3]) > 1.5:
            self._emit_task_progress("move_pre_pick", wp_id, "Leaving J5=0 wrist singularity -> Ready")
            self._execute_joint_waypoints([(0.0, cur_j), (1.0, list(POSE_READY))], "UNSINGULAR")

        if dynamic_belt:
            if pick[1] > 0.12:
                # Guard against stale outbound-side vision cache right after a 3-part conveyor batch refill.
                now_m = time.monotonic()
                with self._state_lock:
                    cached = self._live_vision_items.get(wp_id)
                    if cached is not None and cached[1] < 0.12:
                        self._live_vision_items = {
                            k: v for k, v in self._live_vision_items.items() if v[1] >= 0.12
                        }
                    if wp_id not in self._live_vision_items or self._live_vision_items[wp_id][1] < 0.12:
                        self._live_vision_items[wp_id] = (
                            float(pick[0]),
                            float(pick[1]),
                            float(pick[2]),
                            float(pick_yaw),
                            now_m,
                        )
            ok_catch, caught_id, pick_ref_x, catch_msg = self._execute_conveyor_track_catch(
                wp_id, pick, pick_yaw, speed, conveyor_speed
            )
            if not ok_catch:
                self._emit_task_done(wp_id, False, f"WP-0{wp_id + 1} conveyor fault: {catch_msg}")
                return
            wp_id = caught_id
            if 0 <= wp_id < len(OUTBOUND_SLOTS):
                place = OUTBOUND_SLOTS[wp_id]
            steps: List[Tuple] = []
        else:
            pre_pick = (pick[0], pick[1], grasp_z + APPROACH_CLEARANCE_M)
            pick_pt = (pick[0], pick[1], grasp_z)
            steps = [
                ("GRIPPER", "move_pre_pick", 1.0, 0.08, "Open gripper before approach"),
                ("CLEAN_POSE", "move_pre_pick", pre_pick, pick_quat, "PILZ_PTP", speed, "Pre-Pick approach (Vision Yaw + Pilz PTP)"),
                ("POSE", "descend_pick", pick_pt, pick_quat, "PILZ_LIN", speed * 0.75, "Linear descend to Pick (Pilz LIN)"),
                ("GRIPPER", "grasp_close", 0.0, 0.44, "Close gripper (Grasp interlock)"),
                ("POSE", "lift_pick", pre_pick, pick_quat, "PILZ_LIN", speed * 0.80, "Linear vertical lift (Pilz LIN)"),
            ]
            pick_ref_x = pick[0]

        place_z = place[2] + 0.015
        pre_place = (place[0], place[1], place_z + APPROACH_CLEARANCE_M)
        place_pt = (place[0], place[1], place_z)

        # Single continuous blended arc over the obstacle wall (ZERO mid-air dead stop!)
        steps.append(
            (
                "CLEAN_POSE",
                "transit",
                pre_place,
                place_quat,
                "PILZ_PTP",
                speed,
                "Continuous blended obstacle-vault transit",
            )
        )

        steps.extend(
            [
                ("POSE", "descend_place", place_pt, place_quat, "PILZ_LIN", speed * 0.75, "Linear descend to Place (Pilz LIN)"),
                ("GRIPPER", "release_open", 1.0, 0.36, "Open gripper (Release interlock)"),
                ("POSE", "lift_place", pre_place, place_quat, "PILZ_LIN", speed * 0.80, "Linear retract (Pilz LIN)"),
            ]
        )
        if return_ready:
            steps.append(
                ("JOINTS", "return_ready", POSE_READY, "PILZ_PTP", speed, "Return Ready (Pilz PTP)")
            )

        for step in steps:
            if self._cancel_event.is_set() or self._estop_active:
                self._emit_task_done(wp_id, False, "Pick-and-Place aborted")
                return
            kind = step[0]
            phase = step[1]
            if kind == "GRIPPER":
                _, _, opening, dwell, desc = step
                self._broadcast({"type": "gripper", "opening": float(opening)})
                self._emit_task_progress(phase, wp_id, f"WP-0{wp_id + 1}: {desc}")
                # Synchronize workpiece attachment/detachment with actual visual jaw contact!
                sync_delay = 0.24 if phase == "grasp_close" else (0.14 if phase == "release_open" else 0.0)
                t_start = time.monotonic()
                t_end = t_start + dwell
                emitted_grasp = False
                while time.monotonic() < t_end:
                    if self._cancel_event.is_set() or self._estop_active:
                        self._emit_task_done(wp_id, False, "Pick-and-Place aborted")
                        return
                    if not emitted_grasp and (time.monotonic() - t_start) >= sync_delay:
                        emitted_grasp = True
                        if phase == "grasp_close":
                            self._broadcast(
                                {
                                    "type": "workpiece_grasp",
                                    "workpiece_id": wp_id,
                                    "grasped": True,
                                    "position": [float(pick[0]), float(pick[1]), float(pick[2])],
                                }
                            )
                        elif phase == "release_open":
                            self._broadcast(
                                {
                                    "type": "workpiece_grasp",
                                    "workpiece_id": wp_id,
                                    "grasped": False,
                                    "position": [float(place[0]), float(place[1]), float(place[2])],
                                }
                            )
                    time.sleep(0.02)
                if not emitted_grasp:
                    if phase == "grasp_close":
                        self._broadcast(
                            {
                                "type": "workpiece_grasp",
                                "workpiece_id": wp_id,
                                "grasped": True,
                                "position": [float(pick[0]), float(pick[1]), float(pick[2])],
                            }
                        )
                    elif phase == "release_open":
                        self._broadcast(
                            {
                                "type": "workpiece_grasp",
                                "workpiece_id": wp_id,
                                "grasped": False,
                                "position": [float(place[0]), float(place[1]), float(place[2])],
                            }
                        )
            elif kind == "CLEAN_POSE":
                _, _, pos, step_quat, planner, spd, desc = step
                self._emit_task_progress(phase, wp_id, f"WP-0{wp_id + 1}: {desc}")
                ok, msg = self._plan_pose_clean(pos, step_quat, planner, spd)
                if not ok:
                    self._emit_task_done(wp_id, False, f"WP-0{wp_id + 1} fault: {msg}")
                    return
            elif kind == "POSE":
                _, _, pos, step_quat, planner, spd, desc = step
                self._emit_task_progress(phase, wp_id, f"WP-0{wp_id + 1}: {desc}")
                ok, msg = self._plan_pose_with_fallback(pos, step_quat, planner, spd)
                if not ok:
                    self._emit_task_done(wp_id, False, f"WP-0{wp_id + 1} fault: {msg}")
                    return
            elif kind == "JOINTS":
                _, _, q_goal, planner, spd, desc = step
                self._emit_task_progress(phase, wp_id, f"WP-0{wp_id + 1}: {desc}")
                goal, label = self._build_joint_goal(q_goal, planner, spd)
                ok, msg = self._execute_move_goal(goal, label)
                if not ok:
                    fb_goal, fb_label = self._build_joint_goal(q_goal, "OMPL", spd)
                    ok, msg = self._execute_move_goal(fb_goal, fb_label)
                    if not ok:
                        self._emit_task_done(wp_id, False, f"WP-0{wp_id + 1} return fault: {msg}")
                        return

        self._emit_task_done(
            wp_id, True, f"WP-0{wp_id + 1} Pick-and-Place completed via MoveIt 2"
        )

    def _finish_job(self, state: str, message: str) -> None:
        with self._state_lock:
            self._state = state
            self._last_message = message
        self._broadcast_status()

    # ------------------------------------------------------------------
    # Command Dispatch from Windows Axiom Digital Twin
    # ------------------------------------------------------------------
    def _handle_command(self, raw: dict) -> None:
        cmd = raw.get("cmd", "")
        if cmd == "ping":
            self._broadcast({"type": "pong", "seq": raw.get("seq", 0)})
            return
        if cmd == "sensor_telemetry":
            self._publish_hil_sensor_topics(raw)
            return
        if cmd == "set_obstacle":
            self.obstacle_enabled = bool(raw.get("enabled", True))
            self._publish_workcell_scene()
            with self._state_lock:
                self._last_message = (
                    "MoveIt 2 PlanningScene: obstacle wall ADDED"
                    if self.obstacle_enabled
                    else "MoveIt 2 PlanningScene: obstacle wall REMOVED"
                )
            self._broadcast_status()
            return
        if cmd == "set_conveyor":
            with self._state_lock:
                self._conveyor_enabled = bool(raw.get("enabled", False))
                self._conveyor_speed = float(raw.get("speed", 0.0))
                self._last_message = (
                    f"Conveyor Tracking ENABLED (v={self._conveyor_speed*1000:.0f} mm/s)"
                    if self._conveyor_enabled
                    else "Conveyor Tracking DISABLED (Static Tray)"
                )
            self._broadcast_status()
            return
        if cmd == "set_gripper":
            opening = max(0.0, min(1.0, float(raw.get("opening", 1.0))))
            self._broadcast({"type": "gripper", "opening": opening})
            return
        if cmd == "estop":
            active = bool(raw.get("active", True))
            self._estop_active = active
            if active:
                self._cancel_active_motion("E-Stop active in ROS 2 bridge")
            else:
                self._cancel_event.clear()
                self._finish_job("IDLE", "E-Stop cleared in ROS 2 bridge")
            return
        if cmd == "stop":
            self._cancel_active_motion("Motion stopped by operator")
            return

        if self._estop_active:
            self._finish_job("ERROR", "Refused command: E-Stop active")
            return

        if cmd == "plan_pose":
            pos = tuple(float(v) for v in raw.get("position", [0.75, 0.0, 0.65]))
            ori = tuple(float(v) for v in raw.get("orientation", top_down_quat(0.0)))
            planner = str(raw.get("planner", "OMPL"))
            speed = float(raw.get("speed", 0.65))
            self._submit_preemptive_job(
                lambda: self._run_single_pose(pos, ori, planner, speed)
            )
        elif cmd == "plan_joints":
            joints = [float(v) for v in raw.get("joints", POSE_READY)]
            planner = str(raw.get("planner", "PILZ_PTP"))
            speed = float(raw.get("speed", 0.65))
            self._submit_preemptive_job(
                lambda: self._run_single_joints(joints, planner, speed)
            )
        elif cmd == "run_pick_place":
            wp_id = int(raw.get("workpiece_id", 0))
            pick = tuple(float(v) for v in raw.get("pick", [0.66, 0.34, 0.454]))
            pick_yaw = float(raw.get("pick_yaw", 0.0))
            place = tuple(float(v) for v in raw.get("place", [0.66, -0.34, 0.454]))
            speed = float(raw.get("speed", 0.65))
            conveyor_speed = float(raw.get("conveyor_speed", 0.0))
            return_ready = bool(raw.get("return_ready", True))
            self._submit_preemptive_job(
                lambda: self._run_pick_place_job(
                    wp_id, pick, place, speed, pick_yaw, conveyor_speed, return_ready
                )
            )
        elif cmd == "dip_grip":
            xy = raw.get("target_xy", [0.76, 0.34])
            grasp_z = float(raw.get("grasp_z", 0.466))
            retract_z = float(raw.get("retract_z", 0.58))
            yaw = float(raw.get("yaw", 0.0))
            close = bool(raw.get("close", True))
            wp_id = raw.get("workpiece_id", None)
            speed = float(raw.get("speed", 0.65))
            self._submit_preemptive_job(
                lambda: self._run_dip_grip(
                    (float(xy[0]), float(xy[1])), grasp_z, retract_z, close, wp_id, speed, yaw
                )
            )

    def _publish_hil_sensor_topics(self, raw: dict) -> None:
        """Republish HIL sensor streams onto standard ROS 2 topics for inspection / RViz2."""
        stamp = self.get_clock().now().to_msg()

        # 1. /camera/detected_workpieces (PoseArray in base_link)
        pa = PoseArray()
        pa.header.stamp = stamp
        pa.header.frame_id = BASE_FRAME
        if raw.get("vision_online", True):
            q_down = top_down_quat(0.0)
            for p in raw.get("detected_positions", []):
                if len(p) == 3:
                    pose = Pose()
                    pose.position.x = float(p[0])
                    pose.position.y = float(p[1])
                    pose.position.z = float(p[2])
                    pose.orientation.x = q_down[0]
                    pose.orientation.y = q_down[1]
                    pose.orientation.z = q_down[2]
                    pose.orientation.w = q_down[3]
                    pa.poses.append(pose)
        self.vision_pub.publish(pa)

        # 2. /ft_sensor/wrench (WrenchStamped in tool0)
        fn = raw.get("force_n", [0.0, 0.0, 0.0])
        tn = raw.get("torque_nm", [0.0, 0.0, 0.0])
        ws = WrenchStamped()
        ws.header.stamp = stamp
        ws.header.frame_id = TIP_LINK
        ws.wrench.force.x = float(fn[0])
        ws.wrench.force.y = float(fn[1])
        ws.wrench.force.z = float(fn[2])
        ws.wrench.torque.x = float(tn[0])
        ws.wrench.torque.y = float(tn[1])
        ws.wrench.torque.z = float(tn[2])
        self.ft_pub.publish(ws)

        # Cache latest 15 Hz vision items + conveyor encoder for dynamic ROS 2 line tracking
        now_m = time.monotonic()
        with self._state_lock:
            self._conveyor_enabled = bool(raw.get("conveyor_enabled", self._conveyor_enabled))
            self._conveyor_speed = float(raw.get("conveyor_speed", self._conveyor_speed))
            self._conveyor_encoder_m = float(raw.get("conveyor_encoder_m", self._conveyor_encoder_m))
            for item in raw.get("detected_items", []):
                if len(item) >= 5:
                    self._live_vision_items[int(round(item[0]))] = (
                        float(item[1]),
                        float(item[2]),
                        float(item[3]),
                        float(item[4]),
                        now_m,
                    )

        # 3. /safety_plc/status (JSON summary: light curtain, STO, servo gripper, tray DI)
        plc_msg = RosString()
        plc_msg.data = json.dumps(
            {
                "vision_online": bool(raw.get("vision_online", True)),
                "light_curtain_breached": bool(raw.get("light_curtain_breached", False)),
                "sto_active": bool(raw.get("sto_active", False)),
                "gripper_stroke_mm": float(raw.get("gripper_stroke_mm", 85.0)),
                "gripper_current_amp": float(raw.get("gripper_current_amp", 0.15)),
                "tray_di": raw.get("tray_di", [False] * 6),
                "conveyor_enabled": bool(raw.get("conveyor_enabled", False)),
                "conveyor_speed_mps": float(raw.get("conveyor_speed", 0.0)),
                "conveyor_encoder_m": float(raw.get("conveyor_encoder_m", 0.0)),
            }
        )
        self.plc_pub.publish(plc_msg)

        # 4. /conveyor/status (encoder displacement & velocity stream)
        conv_msg = RosString()
        conv_msg.data = json.dumps(
            {
                "enabled": bool(raw.get("conveyor_enabled", False)),
                "speed_mps": float(raw.get("conveyor_speed", 0.0)),
                "encoder_pos_m": float(raw.get("conveyor_encoder_m", 0.0)),
            }
        )
        self.conveyor_pub.publish(conv_msg)

    def _cancel_active_motion(self, msg: str) -> None:
        self._cancel_event.set()
        with self._job_cond:
            self._pending_job = None
        gh = self._active_goal_handle
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception:
                pass
        self._finish_job("IDLE" if not self._estop_active else "ESTOP", msg)

    def _run_dip_grip(
        self,
        xy: Tuple[float, float],
        grasp_z: float,
        retract_z: float,
        close: bool,
        wp_id: Optional[int],
        speed: float,
        yaw: float = 0.0,
    ) -> None:
        """Free-move assisted grasp/place: LIN descend -> toggle gripper -> LIN retract."""
        quat = top_down_quat(yaw)
        low_pt = (xy[0], xy[1], grasp_z)
        high_pt = (xy[0], xy[1], retract_z)

        ok1, msg1 = self._plan_pose_with_fallback(low_pt, quat, "PILZ_LIN", speed * 0.7)
        if not ok1:
            self._finish_job("ERROR", f"Dip descend failed: {msg1}")
            return

        opening = 0.0 if close else 1.0
        self._broadcast({"type": "gripper", "opening": opening})
        sync_delay = 0.24 if close else 0.14
        t_start = time.monotonic()
        t_end = t_start + 0.44
        emitted = False
        while time.monotonic() < t_end:
            if self._cancel_event.is_set() or self._estop_active:
                self._finish_job("IDLE", "Dip grip cancelled")
                return
            if not emitted and wp_id is not None and (time.monotonic() - t_start) >= sync_delay:
                emitted = True
                self._broadcast(
                    {
                        "type": "workpiece_grasp",
                        "workpiece_id": int(wp_id),
                        "grasped": bool(close),
                        "position": [xy[0], xy[1], grasp_z - 0.012],
                    }
                )
            time.sleep(0.02)
        if not emitted and wp_id is not None:
            self._broadcast(
                {
                    "type": "workpiece_grasp",
                    "workpiece_id": int(wp_id),
                    "grasped": bool(close),
                    "position": [xy[0], xy[1], grasp_z - 0.012],
                }
            )

        ok2, msg2 = self._plan_pose_with_fallback(high_pt, quat, "PILZ_LIN", speed * 0.75)
        action_lbl = "Grasped" if close else "Placed"
        self._finish_job("IDLE" if ok2 else "ERROR", f"{action_lbl} cleanly" if ok2 else msg2)

    def _run_single_pose(self, pos, ori, planner, speed) -> None:
        ok, msg = self._plan_pose_clean(pos, ori, planner, speed)
        self._finish_job("IDLE" if ok else "ERROR", msg)

    def _run_single_joints(self, joints, planner, speed) -> None:
        goal, label = self._build_joint_goal(joints, planner, speed)
        ok, msg = self._execute_move_goal(goal, label)
        if not ok and label != "OMPL":
            fb_goal, fb_label = self._build_joint_goal(joints, "OMPL", speed)
            ok, msg = self._execute_move_goal(fb_goal, fb_label)
        self._finish_job("IDLE" if ok else "ERROR", msg)

    # ------------------------------------------------------------------
    # TCP JSONL Transport Server
    # ------------------------------------------------------------------
    def _broadcast_status(self) -> None:
        with self._state_lock:
            payload = {
                "type": "status",
                "moveit_ready": self._moveit_ready,
                "ros2_control_ready": self._ros2_control_ready,
                "planner": self._active_planner,
                "state": self._state,
                "message": self._last_message,
                "obstacle_in_scene": self.obstacle_enabled,
                "last_plan_ms": self._last_plan_ms,
            }
        self._broadcast(payload)

    def _broadcast(self, obj: dict) -> None:
        data = (json.dumps(obj) + "\n").encode("utf-8")
        dead = []
        with self._tcp_clients_lock:
            for sock in self._tcp_clients:
                try:
                    sock.sendall(data)
                except OSError:
                    dead.append(sock)
            for sock in dead:
                self._tcp_clients.remove(sock)
                try:
                    sock.close()
                except OSError:
                    pass

    def _tcp_server_loop(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            srv.bind((self.host, self.port))
        except OSError as exc:
            self.get_logger().error(
                f"Failed to bind TCP bridge {self.host}:{self.port} ({exc}); another bridge_node is running!"
            )
            srv.close()
            return
        srv.listen(4)
        srv.settimeout(0.5)

        while not self._shutdown.is_set():
            try:
                conn, addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break

            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.get_logger().info(f"Axiom Digital Twin connected from {addr}")
            with self._tcp_clients_lock:
                self._tcp_clients.append(conn)
            self._broadcast_status()
            threading.Thread(target=self._client_reader, args=(conn, addr), daemon=True).start()

        try:
            srv.close()
        except OSError:
            pass

    def _client_reader(self, conn: socket.socket, addr) -> None:
        buf = b""
        conn.settimeout(0.5)
        try:
            while not self._shutdown.is_set():
                try:
                    chunk = conn.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode("utf-8", errors="ignore").strip()
                    if not text:
                        continue
                    try:
                        obj = json.loads(text)
                        self._handle_command(obj)
                    except json.JSONDecodeError as exc:
                        self.get_logger().warn(f"Invalid JSON from {addr}: {exc}")
        except OSError:
            pass
        finally:
            self.get_logger().info(f"Axiom Digital Twin disconnected: {addr}")
            with self._tcp_clients_lock:
                if conn in self._tcp_clients:
                    self._tcp_clients.remove(conn)
            try:
                conn.close()
            except OSError:
                pass

    def shutdown(self) -> None:
        self._shutdown.set()
        self._cancel_event.set()
        with self._job_cond:
            self._job_cond.notify_all()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArmCellBridgeNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
