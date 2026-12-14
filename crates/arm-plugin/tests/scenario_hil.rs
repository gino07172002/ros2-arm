//! Deterministic headless integration test running the full Axiom runtime + ArmCellPlugin
//! + `content/arm-cell` + `scenarios/pick_and_place.scenario.json`, covering:
//! - Vision-guided Pick-and-Place cycle with obstacle wall enabled
//! - Photoelectric tray presence DI (`OUT1`)
//! - Safety Light Curtain breach -> Hardware STO E-Stop interlock & reset
//! - Overhead RGB-D camera offline -> Blind-pick refusal (`task_phase == "fault"`)

use std::path::PathBuf;

#[test]
fn headless_pick_and_place_and_hil_sensor_interlocks() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf();
    let pack_dir = root.join("content").join("arm-cell");
    let scenario_path = root.join("scenarios").join("pick_and_place.scenario.json");

    std::env::set_current_dir(&root).expect("chdir to workspace root");

    let registry = axiom_runtime::installed_registry().with(arm_plugin::ArmCellPlugin);
    let world_raw = std::fs::read_to_string(pack_dir.join("world.json"))
        .expect("read content/arm-cell/world.json");
    let world: axiom_core::World = serde_json::from_str(&world_raw).expect("parse world.json");
    let raw = std::fs::read_to_string(&scenario_path).expect("read pick_and_place.scenario.json");
    let scenario: axiom_runtime::scenario::Scenario =
        serde_json::from_str(&raw).expect("parse scenario JSON");

    let report = axiom_runtime::scenario::run_with_saves(world, 1, registry, scenario, None)
        .expect("run headless scenario");

    assert!(
        report["ok"].as_bool() == Some(true),
        "scenario assertions failed: {report}"
    );
}

#[test]
fn headless_moving_conveyor_tracking_and_sto_halt() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf();
    let pack_dir = root.join("content").join("arm-cell");
    std::env::set_current_dir(&root).expect("chdir to workspace root");

    let registry = axiom_runtime::installed_registry().with(arm_plugin::ArmCellPlugin);
    let world_raw = std::fs::read_to_string(pack_dir.join("world.json"))
        .expect("read content/arm-cell/world.json");
    let world: axiom_core::World = serde_json::from_str(&world_raw).expect("parse world.json");

    // Inline deterministic scenario proving:
    // 1. Enabling conveyor belt at 65 mm/s advances encoder & transports workpieces continuously
    // 2. Randomizing workpieces on the moving belt + running Pick&Place dynamically tracks,
    //    grasps on the move, clears the obstacle wall, and places onto the Outbound pallet
    // 3. Triggering Safety Light Curtain STO immediately stops the conveyor motor (speed_mps == 0)
    let scenario_json = serde_json::json!({
        "ticks": 2100,
        "commands": [
            {
                "tick": 5,
                "operation": {
                    "op": "command",
                    "command": {
                        "kind": "call",
                        "capability": "arm",
                        "action": "set_conveyor",
                        "args": { "enabled": true, "running": true, "speed_mps": 0.065 }
                    }
                }
            },
            {
                "tick": 10,
                "operation": {
                    "op": "command",
                    "command": {
                        "kind": "call",
                        "capability": "arm",
                        "action": "randomize_workpieces",
                        "args": { "seed": 99 }
                    }
                }
            },
            {
                "tick": 20,
                "operation": {
                    "op": "command",
                    "command": {
                        "kind": "call",
                        "capability": "arm",
                        "action": "run_task",
                        "args": { "mode": "single", "continuous": false }
                    }
                }
            },
            {
                "tick": 2000,
                "operation": {
                    "op": "assert",
                    "assertion": {
                        "kind": "call",
                        "action": "arm.inspect",
                        "pointer": "/completed_cycles",
                        "op": "eq",
                        "value": 1
                    }
                }
            },
            {
                "tick": 2000,
                "operation": {
                    "op": "assert",
                    "assertion": {
                        "kind": "call",
                        "action": "arm.inspect",
                        "pointer": "/placed_workpieces",
                        "op": "eq",
                        "value": 1
                    }
                }
            },
            {
                "tick": 2000,
                "operation": {
                    "op": "assert",
                    "assertion": {
                        "kind": "call",
                        "action": "arm.inspect",
                        "pointer": "/conveyor/encoder_pos_m",
                        "op": "gt",
                        "value": 0.5
                    }
                }
            },
            {
                "tick": 2020,
                "operation": {
                    "op": "command",
                    "command": {
                        "kind": "call",
                        "capability": "arm",
                        "action": "set_sensor_fault",
                        "args": { "light_curtain_breach": true }
                    }
                }
            },
            {
                "tick": 2030,
                "operation": {
                    "op": "assert",
                    "assertion": {
                        "kind": "call",
                        "action": "arm.inspect",
                        "pointer": "/conveyor/speed_mps",
                        "op": "eq",
                        "value": 0.0
                    }
                }
            }
        ],
        "assertions": [
            { "kind": "finite" },
            {
                "kind": "call",
                "action": "arm.inspect",
                "pointer": "/obstacle_collision",
                "op": "eq",
                "value": false
            },
            {
                "kind": "call",
                "action": "arm.inspect",
                "pointer": "/obstacle_collision_ticks",
                "op": "eq",
                "value": 0
            },
            {
                "kind": "call",
                "action": "arm.inspect",
                "pointer": "/conveyor/enabled",
                "op": "eq",
                "value": true
            }
        ]
    });
    let scenario: axiom_runtime::scenario::Scenario =
        serde_json::from_value(scenario_json).expect("parse inline conveyor scenario");

    let report = axiom_runtime::scenario::run_with_saves(world, 1, registry, scenario, None)
        .expect("run headless conveyor tracking scenario");

    assert!(
        report["ok"].as_bool() == Some(true),
        "conveyor tracking scenario assertions failed: {report}"
    );
}

#[test]
fn headless_continuous_conveyor_4_cycles_batch_refill_zero_wall_collisions() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf();
    let pack_dir = root.join("content").join("arm-cell");
    std::env::set_current_dir(&root).expect("chdir to workspace root");

    let registry = axiom_runtime::installed_registry().with(arm_plugin::ArmCellPlugin);
    let world_raw = std::fs::read_to_string(pack_dir.join("world.json"))
        .expect("read content/arm-cell/world.json");
    let world: axiom_core::World = serde_json::from_str(&world_raw).expect("parse world.json");

    // Run Continuous Auto mode with moving conveyor belt ALL THE WAY through:
    // Block 1 -> Block 2 -> Block 3 -> Outbound-Full Auto Batch Refill -> Block 4!
    // Assert zero obstacle-wall collisions across EVERY SINGLE 120 Hz tick.
    let scenario_json = serde_json::json!({
        "ticks": 8400,
        "commands": [
            {
                "tick": 5,
                "operation": {
                    "op": "command",
                    "command": {
                        "kind": "call",
                        "capability": "arm",
                        "action": "set_conveyor",
                        "args": { "enabled": true, "running": true, "speed_mps": 0.065 }
                    }
                }
            },
            {
                "tick": 15,
                "operation": {
                    "op": "command",
                    "command": {
                        "kind": "call",
                        "capability": "arm",
                        "action": "run_task",
                        "args": { "mode": "continuous", "continuous": true }
                    }
                }
            }
        ],
        "assertions": [
            { "kind": "finite" },
            {
                "kind": "call",
                "action": "arm.inspect",
                "pointer": "/completed_cycles",
                "op": "ge",
                "value": 4
            },
            {
                "kind": "call",
                "action": "arm.inspect",
                "pointer": "/obstacle_collision",
                "op": "eq",
                "value": false
            },
            {
                "kind": "call",
                "action": "arm.inspect",
                "pointer": "/obstacle_collision_ticks",
                "op": "eq",
                "value": 0
            }
        ]
    });
    let scenario: axiom_runtime::scenario::Scenario =
        serde_json::from_value(scenario_json).expect("parse 4-cycle conveyor scenario");

    let report = axiom_runtime::scenario::run_with_saves(world, 1, registry, scenario, None)
        .expect("run 4-cycle conveyor batch refill scenario");

    assert!(
        report["ok"].as_bool() == Some(true),
        "4-cycle conveyor batch-refill scenario assertions failed: {report}"
    );
}
