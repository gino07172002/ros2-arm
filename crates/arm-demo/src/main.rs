//! Axiom Engine executable extended with the in-house 6-DOF Robotic Arm Digital Twin plugin.
//! External Axiom Engine crates (`../rust_learn`) remain completely unmodified.

fn main() {
    axiom::main_with(axiom_runtime::installed_registry().with(arm_plugin::ArmCellPlugin));
}
