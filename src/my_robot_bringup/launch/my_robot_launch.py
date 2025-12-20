import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    
    # [08:15] Load the robot description and MoveIt configuration
    # The video uses "six_arm" as the robot name and "arm_moveit_config" as the config package
    moveit_config = (
        MoveItConfigsBuilder("six_arm", package_name="arm_moveit_config")
        .robot_description(
            file_path="config/cobot_trajectory_control.urdf.xacro",
            mappings={"ros2_control_plugin": "true"} # Ensure ros2_control is enabled for Gazebo
        )
        .robot_description_semantic(file_path="config/six_arm.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    # [09:20] Launch Gazebo with an empty world
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                FindPackageShare("gazebo_ros").find("gazebo_ros"),
                "launch",
                "gazebo.launch.py"
            )
        ]),
    )

    # [11:01] Spawn the robot entity in Gazebo
    # Uses the robot_description from moveit_config
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-topic", "robot_description", "-entity", "six_arm"],
        output="screen",
    )

    # [11:52] Spawn Controllers
    # Requires controller_manager to be running (handled by gazebo_ros2_control plugin in URDF)
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    arm_trajectory_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_trajectory_controller", "--controller-manager", "/controller_manager"],
    )

    gripper_action_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_action_controller", "--controller-manager", "/controller_manager"],
    )

    # [12:03] MoveGroup Node
    # CRITICAL: use_sim_time needs to be True to synchronize with Gazebo
    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True}, 
            {"trajectory_execution.allowed_execution_duration_scaling": 2.0},
        ],
    )

    # [13:07] RViz Node
    # Load RViz with the MoveIt configuration
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(
            FindPackageShare("arm_moveit_config").find("arm_moveit_config"),
            "config",
            "moveit.rviz"
        )],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            {"use_sim_time": True}
        ],
    )

    # Ensure controllers spawn after the robot is ready
    # Note: In the video, he might sequence these using RegisterEventHandler or simple launch order
    
    return LaunchDescription([
        gazebo,
        spawn_entity,
        run_move_group_node,
        rviz_node,
        joint_state_broadcaster_spawner,
        arm_trajectory_controller_spawner,
        gripper_action_controller_spawner,
    ])