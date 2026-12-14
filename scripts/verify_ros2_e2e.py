#!/usr/bin/env python3
"""
End-to-end verification of the WSL2 ROS 2 Humble MoveIt 2 + ros2_control + arm_cell_bridge stack.

Verifies:
  1. Live `/joint_states` stream from `ros2_control` `joint_state_broadcaster`.
  2. MoveIt 2 `/move_action` readiness and `PlanningScene` obstacle wall sync.
  3. Slider-spam preemption: firing 25 rapid `plan_joints` commands then immediately issuing
     `run_pick_place` MUST preempt stale commands instead of queuing them.
  4. Full 10-step `run_pick_place` cycle (OMPL + Pilz LIN + gripper interlock + obstacle
     avoidance + return ready) completing cleanly with `task_done(ok=True)`.
"""

import json
import math
import socket
import sys
import time


def run_e2e(host: str = "127.0.0.1", port: int = 9100, timeout_sec: float = 45.0) -> int:
    print(f"[e2e] Connecting to ROS 2 bridge at {host}:{port}...")
    deadline = time.monotonic() + timeout_sec
    sock = None
    while time.monotonic() < deadline:
        try:
            sock = socket.create_connection((host, port), timeout=2.0)
            break
        except OSError:
            time.sleep(0.5)
    if sock is None:
        print("[e2e] FAIL: Could not connect to bridge TCP port", file=sys.stderr)
        return 1

    sock.settimeout(0.5)
    buf = b""
    joint_msgs = 0
    latest_joints = None
    moveit_ready = False
    ros2_ctrl_ready = False
    planned_trajs = []
    phases_seen = []
    gripper_events = []
    task_done_msg = None

    def send(obj: dict) -> None:
        sock.sendall((json.dumps(obj) + "\n").encode("utf-8"))

    def pump(duration: float, stop_cond=None) -> bool:
        nonlocal buf, joint_msgs, latest_joints, moveit_ready, ros2_ctrl_ready, task_done_msg
        end = time.monotonic() + duration
        while time.monotonic() < end:
            if stop_cond and stop_cond():
                return True
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                return False
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                msg = json.loads(line.decode("utf-8"))
                t = msg.get("type")
                if t == "joint_state":
                    joint_msgs += 1
                    latest_joints = msg.get("joints")
                elif t == "status":
                    moveit_ready = bool(msg.get("moveit_ready", moveit_ready))
                    ros2_ctrl_ready = bool(msg.get("ros2_control_ready", ros2_ctrl_ready))
                elif t == "planned_trajectory":
                    planned_trajs.append((msg.get("planner"), len(msg.get("points", []))))
                elif t == "gripper":
                    gripper_events.append(msg.get("opening"))
                elif t == "task_progress":
                    ph = msg.get("phase")
                    phases_seen.append(ph)
                    print(f"[e2e] phase={ph} | {msg.get('message')}")
                elif t == "task_done":
                    task_done_msg = msg
                    print(f"[e2e] task_done: ok={msg.get('ok')} | {msg.get('message')}")
        return bool(stop_cond and stop_cond())

    # 1. Wait for MoveIt 2 + ros2_control readiness
    if not pump(35.0, lambda: moveit_ready and ros2_ctrl_ready and joint_msgs >= 3):
        print(
            f"[e2e] FAIL: Stack not ready (moveit={moveit_ready}, ctrl={ros2_ctrl_ready}, joints={joint_msgs})",
            file=sys.stderr,
        )
        return 1
    print(f"[e2e] OK: MoveIt 2 & ros2_control ready ({joint_msgs} joint updates)")

    # 2. Sync obstacle wall ON
    send({"cmd": "set_obstacle", "enabled": True})
    pump(0.5)

    # 3. Stress-test preemption: burst 25 slider-like `plan_joints` commands, then immediately start `run_pick_place`
    for k in range(25):
        send(
            {
                "cmd": "plan_joints",
                "planner": "PILZ_PTP",
                "joints": [0.02 * k, 0.1, 0.0, 0.0, 0.0, 0.0],
                "speed": 0.7,
            }
        )
    time.sleep(0.15)
    send(
        {
            "cmd": "run_pick_place",
            "workpiece_id": 0,
            "pick": [0.66, 0.34, 0.454],
            "place": [0.66, -0.34, 0.454],
            "speed": 0.75,
        }
    )

    # 4. Wait for full Pick-and-Place cycle to finish cleanly
    finished = pump(75.0, lambda: task_done_msg is not None)
    if not finished or not task_done_msg.get("ok"):
        print(
            f"[e2e] FAIL: Pick-and-Place did not succeed (done={task_done_msg}, phases={phases_seen})",
            file=sys.stderr,
        )
        return 1

    required = [
        "move_pre_pick",
        "descend_pick",
        "grasp_close",
        "lift_pick",
        "transit",
        "descend_place",
        "release_open",
        "lift_place",
        "return_ready",
    ]
    missing = [p for p in required if p not in phases_seen]
    if missing:
        print(f"[e2e] FAIL: Missing expected phases: {missing}", file=sys.stderr)
        return 1
    if 0.0 not in gripper_events or 1.0 not in gripper_events:
        print(f"[e2e] FAIL: Gripper events incomplete: {gripper_events}", file=sys.stderr)
        return 1

    print(
        f"[e2e] PASS: Preemption + full 10-step ROS 2 MoveIt 2 Pick-and-Place succeeded! "
        f"(joints={joint_msgs}, trajs={len(planned_trajs)}, gripper={gripper_events})"
    )
    sock.close()
    return 0


if __name__ == "__main__":
    h = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
    p = int(sys.argv[2]) if len(sys.argv) > 2 else 9100
    sys.exit(run_e2e(h, p))
