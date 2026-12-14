"""
ROS 2 Humble Bringup Launch for Axiom Arm Cell (FANUC M-10iA 6-DOF).

Launches BOTH layers cleanly separated per industry practice:
  [Off-the-Shelf Standard Stack]
    - robot_state_publisher + tf2_ros static_transform_publisher (URDF / TF2)
    - ros2_control_node + joint_state_broadcaster + fanuc_controller (ros2_control HAL)
    - move_group with OMPL (RRTConnect) + Pilz Industrial Motion Planner (PTP/LIN)
    - Optional rviz2 (use_rviz:=true to compare RViz2 side-by-side with Axiom)
  [In-House Custom Layer]
    - arm_cell_bridge (Task Orchestrator + PlanningScene sync + TCP JSONL Digital Twin bridge)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="Launch RViz2 alongside the Windows Axiom Digital Twin HMI",
    )
    port_arg = DeclareLaunchArgument(
        "bridge_port",
        default_value="9100",
        description="TCP JSONL port for Windows Axiom Digital Twin connection",
    )
    obstacle_arg = DeclareLaunchArgument(
        "obstacle_enabled",
        default_value="true",
        description="Whether to publish the center obstacle wall to MoveIt 2 PlanningScene at startup",
    )

    moveit_config = (
        MoveItConfigsBuilder("moveit_resources_fanuc")
        .robot_description(file_path="config/fanuc.urdf.xacro")
        .robot_description_semantic(file_path="config/fanuc.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .to_moveit_configs()
    )

    move_group_params = moveit_config.to_dict()
    # Explicitly register both OMPL (collision-avoiding free-space) and
    # Pilz Industrial Motion Planner (industrial PTP / LIN).
    move_group_params["planning_pipelines"] = ["ompl", "pilz_industrial_motion_planner"]
    move_group_params["default_planning_pipeline"] = "ompl"
    move_group_params["pilz_industrial_motion_planner"] = {
        "planning_plugin": "pilz_industrial_motion_planner/CommandPlanner",
        "request_adapters": "",
        "default_planner_config": "PTP",
    }

    # 1. MoveIt 2 move_group (Off-the-Shelf Motion Planning & FCL Collision Checking)
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[move_group_params],
    )

    # 2. Static TF: world -> base_link (Off-the-Shelf TF2)
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "world", "base_link"],
    )

    # 3. Robot State Publisher (Off-the-Shelf URDF -> TF2)
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="log",
        parameters=[moveit_config.robot_description],
    )

    # 4. ros2_control Hardware Abstraction Layer (Off-the-Shelf Controller Manager)
    fanuc_cfg_dir = get_package_share_directory("moveit_resources_fanuc_moveit_config")
    ros2_controllers_path = os.path.join(fanuc_cfg_dir, "config", "ros2_controllers.yaml")

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[ros2_controllers_path],
        remappings=[("/controller_manager/robot_description", "/robot_description")],
        output="log",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    fanuc_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["fanuc_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # 5. Optional RViz2 (for side-by-side comparison with custom Axiom Digital Twin HMI)
    rviz_config = os.path.join(fanuc_cfg_dir, "launch", "moveit.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    # 6. In-House Custom Workcell Task Orchestrator & Axiom TCP Bridge
    bridge_node = Node(
        package="arm_cell_bridge",
        executable="bridge_node",
        name="arm_cell_bridge",
        output="screen",
        parameters=[
            {
                "host": "0.0.0.0",
                "port": LaunchConfiguration("bridge_port"),
                "obstacle_enabled": LaunchConfiguration("obstacle_enabled"),
            }
        ],
    )

    return LaunchDescription(
        [
            use_rviz_arg,
            port_arg,
            obstacle_arg,
            static_tf,
            robot_state_publisher,
            ros2_control_node,
            joint_state_broadcaster_spawner,
            fanuc_controller_spawner,
            move_group_node,
            rviz_node,
            bridge_node,
        ]
    )
