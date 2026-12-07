"""
Bringup launch file for the TIAGo Pro deburring demo — fixed base (right arm only).

Copy of agimus_demo_07_fixed_tiago_pro_deburring/launch/bringup.launch.py with
all configuration files (controller, force sensor filter, pylone pose, URDFs,
PlotJuggler layout) loaded from agimus_demo_07_tiago_pro_deburring_ported.
Mocap correction, HPP orchestrator bridge and MPC debugger are removed.

Usage:
    ros2 launch agimus_demo_07_tiago_pro_deburring_ported bringup_control.launch.py use_gazebo:=true
    ros2 launch agimus_demo_07_tiago_pro_deburring_ported bringup_control.launch.py use_gazebo:=true use_force_feedback:=true
    ros2 launch agimus_demo_07_tiago_pro_deburring_ported bringup_control.launch.py use_gazebo:=true use_control_filter:=false
"""

import math
import os
from datetime import datetime

import yaml
from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_entity import LaunchDescriptionEntity
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from agimus_demos_common.launch_utils import (
    generate_default_tiago_pro_args,
    generate_include_launch,
    get_use_sim_time,
)

PKG = "agimus_demo_07_tiago_pro_deburring_ported"


def config_file(name: str) -> str:
    return os.path.join(get_package_share_directory(PKG), "config", name)


with open(config_file("pylone_pose.yaml")) as _f:
    _pp = yaml.safe_load(_f)

PYLONE_X = _pp["pylone_x"]
PYLONE_Y = _pp["pylone_y"]
PYLONE_Z = _pp["pylone_z"]


# Convert quaternion [qx, qy, qz, qw] → roll/pitch/yaw for Gazebo spawn
def _quat_to_rpy(q):
    qx, qy, qz, qw = q
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return roll, pitch, yaw


_quat = _pp.get("pylone_quat", [0.0, 0.0, 0.0, 1.0])
PYLONE_ROLL, PYLONE_PITCH, PYLONE_YAW = _quat_to_rpy(_quat)


def _record_rosbag_script() -> str:
    """scripts/record_rosbag.sh, installed to lib/ and (with scripts/) to share/."""
    candidates = [
        os.path.join(get_package_prefix(PKG), "lib", PKG, "record_rosbag.sh"),
        os.path.join(get_package_share_directory(PKG), "scripts", "record_rosbag.sh"),
    ]
    for path in candidates:
        if os.path.exists(path):
            return path
    raise RuntimeError(f"record_rosbag.sh not found in {candidates}.")


def generate_rosbag_recorder(context: LaunchContext) -> list[LaunchDescriptionEntity]:
    """Records the topics of scripts/record_rosbag.sh (MPC, control, force
    sensor, joint states, diagnostics, logs) from the start of the launch, so
    that controller activation and MPC start are in the bag."""
    if LaunchConfiguration("record_rosbag").perform(context).lower() != "true":
        return []
    # Relative paths are relative to the directory the launch was run from.
    rosbag_dir = os.path.abspath(
        os.path.expanduser(LaunchConfiguration("rosbag_dir").perform(context))
    )
    os.makedirs(rosbag_dir, exist_ok=True)
    output = os.path.join(
        rosbag_dir, f"control_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    )
    profile = LaunchConfiguration("rosbag_profile").perform(context)
    profile_args = ["--light"] if profile == "light" else []
    return [
        LogInfo(msg=f"Recording a rosbag ({profile}) to '{output}'."),
        ExecuteProcess(
            name="record_rosbag",
            cmd=["bash", _record_rosbag_script(), *profile_args, output],
            output="screen",
            # Gives the recorder time to close the bag on Ctrl-C.
            sigterm_timeout="10",
        ),
    ]


def launch_setup(
    context: LaunchContext, *args, **kwargs
) -> list[LaunchDescriptionEntity]:
    use_gazebo = LaunchConfiguration("use_gazebo").perform(context).lower() == "true"

    def simu_params(name: str) -> list[str]:
        """Simulation override of `<name>_params.yaml`, loaded after it."""
        path = config_file(f"{name}_simu_params.yaml")
        return [path] if use_gazebo and os.path.exists(path) else []

    plotjuggler_config_path = PathJoinSubstitution(
        [FindPackageShare(PKG), "plotjuggler", "plotjuggler_view.xml"]
    )

    tiago_robot_launch = generate_include_launch(
        "tiago_pro_common.launch.py",
        extra_launch_arguments={
            "tuck_arm": "False",
            "end_effector_right": "pal-atc",
            "end_effector_left": "pal-pro-gripper",
            "plotjuggler_config_path": plotjuggler_config_path,
        },
    )

    wait_for_non_zero_joints_node = Node(
        package="agimus_demos_common",
        executable="wait_for_non_zero_joints_node",
        parameters=[get_use_sim_time()],
        output="screen",
    )

    environment_publisher_node = Node(
        package="agimus_demos_common",
        executable="string_publisher",
        name="environment_publisher",
        parameters=[
            {
                "topic_name": "environment_description",
                "string_value": ParameterValue(
                    Command(
                        [
                            FindExecutable(name="xacro"),
                            " ",
                            PathJoinSubstitution(
                                [
                                    FindPackageShare(PKG),
                                    "urdf",
                                    "environment.urdf.xacro",
                                ]
                            ),
                            " with_sc:=true",
                            f" pylone_x:={PYLONE_X}",
                            f" pylone_y:={PYLONE_Y}",
                            f" pylone_z:={PYLONE_Z}",
                            f" pylone_roll:={PYLONE_ROLL}",
                            f" pylone_pitch:={PYLONE_PITCH}",
                            f" pylone_yaw:={PYLONE_YAW}",
                        ]
                    ),
                    value_type=str,
                ),
            }
        ],
    )

    use_force_feedback = LaunchConfiguration("use_force_feedback")
    use_control_filter = (
        LaunchConfiguration("use_control_filter").perform(context).lower() == "true"
    )

    # The robot state comes directly from the LFC (`sensor`), the measured
    # force from force_sensor_filter (`wrench`, only published with
    # use_force_feedback:=true; without it x0.f is zero).
    agimus_controller_node = Node(
        package="agimus_controller_ros",
        executable="agimus_controller_node",
        parameters=[
            get_use_sim_time(),
            config_file("agimus_controller_params.yaml"),
            *simu_params("agimus_controller"),
        ],
        remappings=[
            ("robot_description_semantic", "robot_srdf_description"),
            ("wrench", "/force_sensor_filter/wrench"),
            # With the control filter, the raw MPC commands go to it and it
            # publishes the filtered ones on /control, read by the LFC.
            *([("control", "/control_raw")] if use_control_filter else []),
        ],
        output="screen",
    )

    # The fixed demo runs scripts/force_sensor_filter.py; the ported package
    # provides the C++ equivalent, configured by its own parameter files.
    # Only the real robot has joint_torque_state_broadcaster.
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
    force_sensor_filter_node = Node(
        package=PKG,
        executable="force_sensor_filter_node",
        name="force_sensor_filter",
        parameters=[
            get_use_sim_time(),
            config_file("force_sensor_filter_params.yaml"),
            *simu_params("force_sensor_filter"),
        ],
        remappings=joint_states_remap,
        output="screen",
        condition=IfCondition(use_force_feedback),
    )

    # MPC -> /control_raw -> control_filter (500 Hz, first order low-pass of
    # libfranka, 250 Hz cutoff) -> /control -> LFC.
    control_filter_node = Node(
        package=PKG,
        executable="control_filter_node",
        name="control_filter",
        parameters=[
            get_use_sim_time(),
            config_file("control_filter_params.yaml"),
            *simu_params("control_filter"),
        ],
        remappings=[("control_raw", "/control_raw"), ("control", "/control")],
        output="screen",
    )

    spawn_pylone_node = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name",
            "pylone",
            "-string",
            Command(
                [
                    FindExecutable(name="xacro"),
                    " ",
                    PathJoinSubstitution(
                        [FindPackageShare(PKG), "urdf", "pylone.urdf.xacro"]
                    ),
                ]
            ),
            "-x",
            str(PYLONE_X),
            "-y",
            str(PYLONE_Y),
            "-z",
            str(PYLONE_Z),
            "-R",
            str(PYLONE_ROLL),
            "-P",
            str(PYLONE_PITCH),
            "-Y",
            str(PYLONE_YAW),
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_gazebo")),
    )

    return [
        *generate_rosbag_recorder(context),
        tiago_robot_launch,
        spawn_pylone_node,
        wait_for_non_zero_joints_node,
        environment_publisher_node,
        force_sensor_filter_node,
        *([control_filter_node] if use_control_filter else []),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=wait_for_non_zero_joints_node,
                on_exit=[agimus_controller_node],
            )
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_control_filter",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "Launch control_filter_node between the MPC and the LFC: "
                    "agimus_controller_node publishes on /control_raw, the "
                    "node low-pass filters the commands (first order filter "
                    "of libfranka, see config/control_filter_params.yaml) at "
                    "500 Hz and publishes them on /control for the LFC."
                ),
            ),
            DeclareLaunchArgument(
                "use_force_feedback",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Launch force_sensor_filter_node (right arm F/T sensor: "
                    "bias, tool weight, low-pass), whose ~/wrench is the "
                    "measured force of agimus_controller_node (x0.f). "
                    "Without it x0.f is zero. The contact regime of the MPC "
                    "follows the force weights of the reference either way."
                ),
            ),
            DeclareLaunchArgument(
                "record_rosbag",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "Record the topics of scripts/record_rosbag.sh (MPC, "
                    "control, force sensor, joint states, diagnostics, logs) "
                    "from the start of the launch."
                ),
            ),
            DeclareLaunchArgument(
                "rosbag_profile",
                default_value="light",
                choices=["light", "full"],
                description=(
                    "'light': topics published on this computer or at low rate "
                    "by the robot. 'full': also the 1 kHz robot topics (/sensor, "
                    "/lfc_debug, F/T wrench, ...), which loads the real time "
                    "loop of the LFC on the robot."
                ),
            ),
            DeclareLaunchArgument(
                "rosbag_dir",
                default_value="/home/kwojciecho/Documents/tiago_pro_nix/src/rosbags",
                description=(
                    "Directory of the recorded rosbags, one "
                    "control_<date>_<time> bag per launch. A relative path is "
                    "resolved against the directory the launch was run from."
                ),
            ),
        ]
        + generate_default_tiago_pro_args()
        + [OpaqueFunction(function=launch_setup)]
    )
