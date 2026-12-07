"""Launches only the deburring path planner.

Meant to be run next to `bringup.launch.py launch_planner:=false`, which
starts the robot and the MPC (joint states, buffer size of agimus_controller).
It also starts RViz, which the bringup leaves out with `launch_planner:=false`,
and its own copy of the description publisher of the bringup
(`/environment_description`, see `generate_description_publishers()`), so
that the planner does not depend on the one of the bringup. The pylone pose
is hardcoded in the planner (no `pylone_link` TF). The planner can then be restarted without restarting
the rest of the demo:

    ros2 launch agimus_demo_07_tiago_pro_deburring_ported bringup.launch.py \
        launch_planner:=false ...
    ros2 launch agimus_demo_07_tiago_pro_deburring_ported planner.launch.py

`use_gazebo` has to match the value given to the bringup.
"""

import importlib.util
import os

from agimus_demos_common.launch_utils import get_use_sim_time
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_entity import LaunchDescriptionEntity
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _load_bringup():
    """Loads bringup.launch.py (same directory) to share its constants."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bringup.launch.py")
    spec = importlib.util.spec_from_file_location("_demo_07_ported_bringup", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bringup = _load_bringup()
PKG = bringup.PKG
config_file = bringup.config_file
generate_description_publishers = bringup.generate_description_publishers


def launch_setup(
    context: LaunchContext, *args, **kwargs
) -> list[LaunchDescriptionEntity]:
    use_gazebo = LaunchConfiguration("use_gazebo").perform(context).lower() == "true"
    smooth_with_ocp = (
        LaunchConfiguration("smooth_with_ocp").perform(context).lower() == "true"
    )

    # Only the real robot has joint_torque_state_broadcaster (with the
    # absolute_position interface).
    joint_states_remap = (
        [
            (
                "/joint_torque_state_broadcaster/dynamic_joint_states",
                "/dynamic_joint_states",
            )
        ]
        if use_gazebo
        else []
    )
    simu_params = (
        [config_file("deburring_path_planner_simu_params.yaml")] if use_gazebo else []
    )

    # Same node as in bringup.launch.py, keep both in sync.
    deburring_path_planner = Node(
        package=PKG,
        executable="deburring_path_planner",
        name="deburring_path_planner_node",
        output="both",
        parameters=[
            get_use_sim_time(),
            ParameterFile(
                param_file=config_file("deburring_path_planner_params.yaml"),
                allow_substs=True,
            ),
            # Given as a file: its node keyed entries override the file above,
            # a dict would only be a wildcard entry.
            *simu_params,
            {
                "generators_params.trajectory_smoother": (
                    "ocp" if smooth_with_ocp else "none"
                ),
                "generators_params.precomputed_replay_speed_scale": ParameterValue(
                    LaunchConfiguration("precomputed_replay_speed_scale"),
                    value_type=float,
                ),
            },
        ],
        # Single robot and environment descriptions: the `/robot_description`
        # published by the robot is used for both the HPP and the OCP models.
        remappings=[
            ("/robot_description_with_collision", "/robot_description"),
            ("/environment_description_with_collision", "/environment_description"),
            ("/environment_description_without_collision", "/environment_description"),
        ]
        + joint_states_remap,
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        parameters=[get_use_sim_time()],
        arguments=["--display-config", LaunchConfiguration("rviz_config_path")],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return [
        # Suffixed names: the bringup runs the same publishers.
        *generate_description_publishers(name_suffix="_planner"),
        deburring_path_planner,
        rviz_node,
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "use_gazebo",
            default_value="false",
            description="Whether the bringup runs in Gazebo (sim time, simulation "
            "parameters and joint states topic). Has to match the bringup.",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Whether to start RViz.",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "rviz_config_path",
            default_value=PathJoinSubstitution(
                [FindPackageShare(PKG), "rviz", "tiago_pro_deburring.rviz"]
            ),
            description="Path to RViz configuration file.",
        ),
        DeclareLaunchArgument(
            "smooth_with_ocp",
            default_value="false",
            description="Whether to optimize HPP trajectories with an OCP.",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "use_viser",
            default_value="false",
            description="Whether to display the last planned HPP path in Viser.",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "use_collision_viser",
            default_value="false",
            description="Whether to open the Viser window of the collision models "
            "and pairs of the OCP smoother (port 8082, last planned path).",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "use_precomputed_trajectories",
            default_value="false",
            description="Whether to use paths that were previously precomputed.",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "precomputed_replay_speed_scale",
            default_value="1.0",
            description="Replay speed scale for precomputed trajectories. >1.0 is faster.",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
