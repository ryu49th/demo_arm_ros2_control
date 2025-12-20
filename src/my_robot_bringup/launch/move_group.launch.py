import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    # 1. Load the config
    moveit_config = MoveItConfigsBuilder("my_robot", package_name="my_robot_moveit_config").to_moveit_configs()

    # 2. Define standard MoveGroup arguments (copied from the library)
    allow_trajectory_execution = LaunchConfiguration("allow_trajectory_execution")
    publish_monitored_planning_scene = LaunchConfiguration("publish_monitored_planning_scene")
    capabilities = LaunchConfiguration("capabilities")
    disable_capabilities = LaunchConfiguration("disable_capabilities")

    # 3. Create the MoveGroup Node MANUALLY
    # This allows us to inject {'use_sim_time': True}
    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": True,  # <--- THE CRITICAL FIX
                "trajectory_execution.allowed_start_tolerance": 0.1,
                "default_planning_pipeline": "ompl",
                "publish_robot_description_semantic": True,
                "allow_trajectory_execution": allow_trajectory_execution,
                "capabilities": ParameterValue(capabilities, value_type=str),
                "disable_capabilities": ParameterValue(disable_capabilities, value_type=str),
                "publish_planning_scene": publish_monitored_planning_scene,
                "publish_geometry_updates": publish_monitored_planning_scene,
                "publish_state_updates": publish_monitored_planning_scene,
                "publish_transforms_updates": publish_monitored_planning_scene,
                "monitor_dynamics": False,
            },
        ],
    )

    # 4. Return the Description
    return LaunchDescription([
        DeclareLaunchArgument("allow_trajectory_execution", default_value="true"),
        DeclareLaunchArgument("publish_monitored_planning_scene", default_value="true"),
        DeclareLaunchArgument("capabilities", default_value=""),
        DeclareLaunchArgument("disable_capabilities", default_value=""),
        run_move_group_node,
    ])