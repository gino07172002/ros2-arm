//! Pure-Rust robotic arm kinematics, trajectory interpolation, and real-time safety supervisor.
//!
//! Designed with zero game-engine or ROS dependencies so it can be unit-tested deterministically
//! and shared across digital twins, real-time control loops, and headless CI verification.

pub mod kinematics;
pub mod model;
pub mod safety;
pub mod sensors;
pub mod trajectory;

pub use kinematics::{
    forward_kinematics, geometric_jacobian, manipulability, orientation_error, solve_ik_dls,
    solve_ik_multi_seed, FkResult, IkConfig, IkResult,
};
pub use model::{
    axiom_point_to_ros, axiom_ray_to_ros, axiom_to_ros_mat, clamp_joints, link6_to_tool0_quat,
    ros_point_to_axiom, ros_to_axiom_mat, ros_to_axiom_quat, top_down_orientation, JointSpec, Pose,
    BASE_ELEVATION_M, CONVEYOR_TOP_Z_ROS, CONVEYOR_TRACK_X_MAX, CONVEYOR_TRACK_X_MIN,
    CONVEYOR_X_MAX, CONVEYOR_X_MIN, CONVEYOR_Y_CENTER, CONVEYOR_Y_HALF_W, FANUC_M10IA_JOINTS,
    NUM_JOINTS, POSE_HOME, POSE_READY, POSE_ZERO, TABLE_TOP_Z_ROS, TCP_OFFSET_Z,
};
pub use safety::{
    check_links_against_aabb, Aabb, SafetyLevel, SafetyReport, SafetySupervisor, OBSTACLE_WALL_BOX,
    TABLE_FOOTPRINT_MAX, TABLE_FOOTPRINT_MIN, WORKSPACE_FENCE,
};
pub use sensors::{
    base_to_camera_optical, camera_height_axiom, camera_optical_to_base, evaluate_sensors,
    obstacle_aabb_center, project_base_to_pixel, ray_occluded_by_sphere, unproject_pixel_to_base,
    ConveyorEncoderState, GraspStatus, GripperFeedback, SafetyPlcState, SensorFaultInjection,
    SensorSuiteState, VisionDetection, VisionState, WrenchReading, CAMERA_POS_ROS, CAM_CX, CAM_CY,
    CAM_FX, CAM_FY, CAM_HEIGHT, CAM_WIDTH, FT_OVERLOAD_THRESHOLD_N, LIGHT_CURTAIN_POST_A_ROS,
    LIGHT_CURTAIN_POST_B_ROS, WORKPIECE_MASS_KG,
};
pub use trajectory::{
    concat_trajectories, plan_lin, plan_ptp, quintic_scale, quintic_velocity_scale, MotionType,
    Trajectory, TrajectoryPoint,
};

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    #[test]
    fn fk_zero_pose_matches_fanuc_urdf() {
        let fk = forward_kinematics(POSE_ZERO);
        // Sum of URDF offsets at zero pose:
        // x = 0.150 + 0.640 + 0.100 = 0.890
        // y = 0.0
        // z = 0.450 + 0.600 + 0.200 = 1.250
        let tool0 = fk.tool0_pose();
        assert!((tool0.position - Vec3::new(0.890, 0.0, 1.250)).length() < 1e-5);
        // tool0 +Z must point along +X in base_link frame.
        let tool_z = tool0.rotation * Vec3::Z;
        assert!((tool_z - Vec3::X).length() < 1e-5);
        // TCP extends +TCP_OFFSET_Z along tool0 +Z (= +X at zero pose).
        let tcp = fk.tcp_pose();
        assert!((tcp.position - Vec3::new(0.890 + TCP_OFFSET_Z, 0.0, 1.250)).length() < 1e-5);
    }

    #[test]
    fn ros_axiom_frame_conversion_is_proper_rotation() {
        let m = ros_to_axiom_mat();
        assert!((m.determinant() - 1.0).abs() < 1e-5);
        let p_ros = Vec3::new(0.8, 0.35, 0.50);
        let p_ax = ros_point_to_axiom(p_ros);
        assert!((p_ax - Vec3::new(0.8, 0.50 + BASE_ELEVATION_M, -0.35)).length() < 1e-5);
        let roundtrip = axiom_point_to_ros(p_ax);
        assert!((roundtrip - p_ros).length() < 1e-5);
    }

    #[test]
    fn geometric_jacobian_matches_finite_differences() {
        let q = [0.35, 0.42, -0.28, 0.20, -0.85, 0.50];
        let fk = forward_kinematics(q);
        let j = geometric_jacobian(&fk);
        let eps = 1e-4_f32;
        let base_pose = fk.tcp_pose();

        for col in 0..NUM_JOINTS {
            let mut q_plus = q;
            q_plus[col] += eps;
            let fk_plus = forward_kinematics(q_plus);
            let p_plus = fk_plus.tcp_pose();

            let dv = (p_plus.position - base_pose.position) / eps;
            let dw = orientation_error(base_pose.rotation, p_plus.rotation) / eps;

            assert!((j[0][col] - dv.x).abs() < 2e-3, "Jv.x col {col}");
            assert!((j[1][col] - dv.y).abs() < 2e-3, "Jv.y col {col}");
            assert!((j[2][col] - dv.z).abs() < 2e-3, "Jv.z col {col}");
            assert!((j[3][col] - dw.x).abs() < 2e-3, "Jw.x col {col}");
            assert!((j[4][col] - dw.y).abs() < 2e-3, "Jw.y col {col}");
            assert!((j[5][col] - dw.z).abs() < 2e-3, "Jw.z col {col}");
        }
    }

    #[test]
    fn dls_ik_roundtrip_reaches_pick_and_place_targets() {
        let targets = [
            Pose::new(Vec3::new(0.75, 0.35, 0.52), top_down_orientation(0.0)),
            Pose::new(Vec3::new(0.75, -0.35, 0.52), top_down_orientation(0.0)),
            Pose::new(Vec3::new(0.88, 0.20, 0.72), top_down_orientation(0.4)),
            Pose::new(Vec3::new(0.62, -0.25, 0.65), top_down_orientation(-0.5)),
        ];
        let mut seed = POSE_READY;
        for target in targets {
            let res = solve_ik_multi_seed(seed, target, IkConfig::default());
            assert!(
                res.converged,
                "IK failed for {:?}: pos_err={}, rot_err={}",
                target.position, res.pos_error_m, res.rot_error_rad
            );
            assert!(res.pos_error_m < 0.001);
            assert!(res.rot_error_rad < 0.005);
            seed = res.joints;
        }
    }

    #[test]
    fn quintic_and_lin_trajectory_are_smooth() {
        assert_eq!(quintic_scale(0.0), 0.0);
        assert_eq!(quintic_scale(1.0), 1.0);
        assert_eq!(quintic_velocity_scale(0.0), 0.0);
        assert_eq!(quintic_velocity_scale(1.0), 0.0);

        let start = solve_ik_multi_seed(
            POSE_READY,
            Pose::new(Vec3::new(0.75, 0.35, 0.75), top_down_orientation(0.0)),
            IkConfig::default(),
        );
        assert!(start.converged);
        let goal = Pose::new(Vec3::new(0.75, 0.35, 0.48), top_down_orientation(0.0));
        let traj = plan_lin(start.joints, goal, 0.7, "descend").expect("LIN plan");
        assert!(traj.duration() > 0.3);
        let (q_end, _, done) = traj.sample(traj.duration() + 0.1).unwrap();
        assert!(done);
        let end_pose = forward_kinematics(q_end).tcp_pose();
        assert!((end_pose.position - goal.position).length() < 0.002);
    }

    #[test]
    fn safety_supervisor_detects_obstacle_fence_and_estop() {
        let mut sup = SafetySupervisor::default();
        // Pose pointing straight through the center obstacle wall.
        let hit_ik = solve_ik_multi_seed(
            POSE_READY,
            Pose::new(Vec3::new(0.80, 0.0, 0.55), top_down_orientation(0.0)),
            IkConfig::default(),
        );
        assert!(hit_ik.converged);
        let fk_hit = forward_kinematics(hit_ik.joints);
        let rep = sup.evaluate(hit_ik.joints, [0.0; NUM_JOINTS], &fk_hit);
        assert!(rep.obstacle_collision);
        assert_eq!(rep.level, SafetyLevel::Fault);

        // Disabling obstacle clears collision.
        sup.obstacle_enabled = false;
        let rep_clear = sup.evaluate(hit_ik.joints, [0.0; NUM_JOINTS], &fk_hit);
        assert!(!rep_clear.obstacle_collision);

        // E-Stop latches until explicitly reset.
        sup.trigger_estop("Unit test E-Stop");
        let rep_estop = sup.evaluate(POSE_READY, [0.0; NUM_JOINTS], &forward_kinematics(POSE_READY));
        assert_eq!(rep_estop.level, SafetyLevel::Estop);
        sup.reset_estop();
        let rep_ok = sup.evaluate(POSE_READY, [0.0; NUM_JOINTS], &forward_kinematics(POSE_READY));
        assert_ne!(rep_ok.level, SafetyLevel::Estop);
        // Ready and Home standby poses must be collision-free with obstacle enabled.
        let sup_default = SafetySupervisor::default();
        assert!(
            sup_default.pose_is_safe(POSE_READY),
            "POSE_READY must clear obstacle wall and virtual fence"
        );
        assert!(
            sup_default.pose_is_safe(POSE_HOME),
            "POSE_HOME must clear obstacle wall and virtual fence"
        );
    }

    #[test]
    fn hil_sensors_detect_vision_grasp_ft_overload_and_light_curtain() {
        let mut suite = SensorSuiteState::default();
        let wps = [
            (0usize, "WP-01", Vec3::new(0.66, 0.34, 0.454), 0.35_f32, false, false),
            (1usize, "WP-02", Vec3::new(0.80, 0.34, 0.454), -0.42_f32, false, false),
        ];

        // 1. Vision estimates workpiece within ~3mm of true pose & PLC DI detects Inbound presence.
        evaluate_sensors(
            &mut suite,
            16,
            Vec3::new(0.85, 0.0, 1.05),
            Vec3::new(0.85, 0.0, 1.21),
            Vec3::ZERO,
            1.0,
            1.0,
            true,
            false,
            &wps,
        );
        assert!(suite.vision.online);
        assert!(suite.vision.depth_obstacle_detected);
        assert_eq!(suite.vision.detections.len(), 2);
        assert!(
            !suite.vision.detections[0].occluded && !suite.vision.detections[1].occluded,
            "At POSE_READY, overhead camera must have clear sight to all inbound workpieces"
        );
        assert!((suite.vision.detections[0].estimated_pos_ros - wps[0].2).length() < 0.005);
        assert!((suite.vision.detections[0].yaw_rad - wps[0].3).abs() < 0.03);
        assert!(suite.plc.tray_presence_di[0] && suite.plc.tray_presence_di[1]);
        assert!(!suite.plc.sto_active);

        // 1b. Descending directly above WP-01 occludes WP-01 while WP-02 stays clear.
        evaluate_sensors(
            &mut suite,
            20,
            Vec3::new(0.66, 0.34, 0.54),
            Vec3::new(0.66, 0.34, 0.70),
            Vec3::ZERO,
            1.0,
            1.0,
            true,
            false,
            &wps,
        );
        assert!(suite.vision.detections[0].occluded, "WP-01 should be occluded by gripper");
        assert!(!suite.vision.detections[1].occluded, "WP-02 should remain visible");

        // 2. Servo gripper verifies grasp with ~68mm stroke & >1A current + F/T reads payload weight.
        evaluate_sensors(
            &mut suite,
            24,
            Vec3::new(0.66, 0.34, 0.65),
            Vec3::new(0.66, 0.34, 0.81),
            Vec3::ZERO,
            0.0,
            0.0,
            true,
            true,
            &wps,
        );
        assert_eq!(suite.gripper.status, GraspStatus::GraspVerified);
        assert!(suite.gripper.current_amp > 1.0);
        assert!(suite.wrench.force_n[2] < -3.0);

        // 3. F/T collision overload & Light Curtain breach assert hardware STO.
        suite.faults.ft_collision_spike = true;
        suite.faults.light_curtain_breach = true;
        evaluate_sensors(
            &mut suite,
            32,
            Vec3::new(0.85, 0.0, 1.05),
            Vec3::new(0.85, 0.0, 1.21),
            Vec3::ZERO,
            1.0,
            1.0,
            true,
            false,
            &wps,
        );
        assert!(suite.wrench.overload_fault);
        assert!(suite.plc.light_curtain_breached);
        assert!(suite.plc.sto_active);
    }

    #[test]
    fn camera_pinhole_and_hand_eye_roundtrip() {
        let p = Vec3::new(0.66, 0.34, 0.454);
        let (uv, d, p_cam) = project_base_to_pixel(p).expect("in front of overhead camera");
        assert!((d - (CAMERA_POS_ROS.z - p.z)).abs() < 1e-5);
        assert!(uv[0] > 0.0 && uv[0] < CAM_WIDTH);
        assert!(uv[1] > 0.0 && uv[1] < CAM_HEIGHT);
        let (p_cam_rt, p_base_rt) = unproject_pixel_to_base(uv, d);
        assert!((p_cam_rt - p_cam).length() < 1e-5);
        assert!((p_base_rt - p).length() < 1e-5);
    }

    #[test]
    fn trajectory_safety_rejects_wall_and_table_penetration() {
        let sup = SafetySupervisor::default();
        // Direct underground joint pose must be rejected.
        assert!(sup.check_pose_reason([0.0, 1.25, -0.55, 0.0, -0.5, 0.0]).is_err());

        // Direct LIN move slicing through the center obstacle wall at Z=0.60 must be rejected.
        let start_pose = Pose::new(Vec3::new(0.76, 0.34, 0.60), top_down_orientation(0.0));
        let start_ik = solve_ik_multi_seed(POSE_READY, start_pose, IkConfig::default());
        assert!(start_ik.converged);
        let across_wall = Pose::new(Vec3::new(0.76, -0.34, 0.60), top_down_orientation(0.0));
        let lin = plan_lin(start_ik.joints, across_wall, 0.7, "slice_wall").expect("lin plan");
        assert!(
            sup.trajectory_is_safe(&lin).is_err(),
            "SafetySupervisor must block linear trajectories slicing through obstacle wall"
        );
    }
}
