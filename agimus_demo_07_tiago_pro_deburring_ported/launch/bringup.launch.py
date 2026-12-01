"""
Bringup of the TIAGo Pro deburring demo with the planner ported from Panda
(fixed base, right arm only).

Based on agimus_demo_07_fixed_tiago_pro_deburring/launch/bringup.launch.py
(same robot bringup, agimus_controller and LFC). Differences:

* the HPP orchestrator shell is replaced by the `deburring_path_planner` node
  (port of agimus_demo_07_deburring) driven by `sequencer_node`,
* the force sensor filter is a C++ node, enabled by default,
* the pylone pose of config/pylone_pose.yaml is also published as a TF,
* arm_right_7_joint is removed from the LFC moving joints with a per demo
  override (config/lfc_override*_params.yaml, loaded after the
  agimus_demos_common LFC / JSE parameters), so the MPC and the planner
  control 6 joints; the tool joint is held by its own position controller
  (config/arm_right_7_joint_position_controller.yaml, spawned inactive and
  activated with the LFC by sequencer_node),
* on the real robot (`robot_ip` set), the JSE and LFC parameters of
  agimus_demos_common and the override are copied to `/tmp` on this computer
  (checked by the spawner) and over scp to `pal@<robot_ip>:/tmp` (read by the
  controller manager), and previously loaded LFC/JSE controllers are unloaded,
  before the controllers are spawned,
* no mocap correction, no MPC debugger.

Usage:
    ros2 launch agimus_demo_07_tiago_pro_deburring_ported bringup.launch.py use_gazebo:=true
    ros2 launch agimus_demo_07_tiago_pro_deburring_ported bringup.launch.py robot_ip:=<tiago ip>
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_entity import LaunchDescriptionEntity
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare

from agimus_demos_common.launch_utils import (
    generate_default_tiago_pro_args,
    generate_include_launch,
    get_use_sim_time,
)

PKG = "agimus_demo_07_tiago_pro_deburring_ported"
ROBOT_USER = "pal"
# Names expected by tiago_pro_common.launch.py on the real robot.
REMOTE_PARAMS = {
    "joint_state_estimator_params.yaml": "/tmp/joint_state_estimator_params.yaml",
    "linear_feedback_controller_params.yaml": "/tmp/linear_feedback_controller_params.yaml",
}
# Per demo override of the LFC / JSE parameters (path identical on both computers).
OVERRIDE_REMOTE_PATH = "/tmp/agimus_demo_07_tiago_pro_deburring_ported_lfc_override_params.yaml"
# Position controller of the tool joint (path identical on both computers).
TOOL_JOINT_CONTROLLER = "arm_right_7_joint_position_controller"
TOOL_JOINT_CONTROLLER_FILE = f"{TOOL_JOINT_CONTROLLER}.yaml"
TOOL_JOINT_CONTROLLER_REMOTE_PATH = (
    f"/tmp/agimus_demo_07_tiago_pro_deburring_ported_{TOOL_JOINT_CONTROLLER_FILE}"
)
LFC_CONTROLLERS = ["linear_feedback_controller", "joint_state_estimator"]


def _load_pylone_pose() -> dict:
    path = os.path.join(get_package_share_directory(PKG), "config", "pylone_pose.yaml")
    with open(path) as f:
        pose = yaml.safe_load(f)
    pose.setdefault("pylone_quat", [0.0, 0.0, 0.0, 1.0])
    return pose


# Convert quaternion [qx, qy, qz, qw] -> roll/pitch/yaw for Gazebo spawn
def _quat_to_rpy(q):
    qx, qy, qz, qw = q
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def _chain_or_shutdown(next_actions: list):
    """OnProcessExit callback: continue with `next_actions` on success,
    shut the launch down otherwise."""

    def _on_exit(event, _context):
        if event.returncode == 0:
            return next_actions
        return [
            LogInfo(msg=f"'{event.action.name}' failed (code {event.returncode})."),
            Shutdown(reason=f"Remote setup step '{event.action.name}' failed."),
        ]

    return _on_exit


def generate_remote_setup(
    robot_ip: str, on_done: list[LaunchDescriptionEntity]
) -> list[LaunchDescriptionEntity]:
    """Copy the JSE / LFC parameters to the robot before spawning controllers.

    Same chained-commands logic as franka_remote_hardware.launch.py (Panda
    auxiliary computer): every command starts when the previous one exited
    successfully. Assumes ssh keys are exchanged with `pal@<robot_ip>`.
    """
    remote = f"{ROBOT_USER}@{robot_ip}"
    # Real robot parameters of the LFC / JSE are kept in agimus_demos_common.
    config_dir = os.path.join(
        get_package_share_directory("agimus_demos_common"), "config", "tiago_pro"
    )
    files = {
        os.path.join(config_dir, name): path for name, path in REMOTE_PARAMS.items()
    }
    pkg_config = os.path.join(get_package_share_directory(PKG), "config")
    files[os.path.join(pkg_config, "lfc_override_params.yaml")] = OVERRIDE_REMOTE_PATH
    files[os.path.join(pkg_config, TOOL_JOINT_CONTROLLER_FILE)] = (
        TOOL_JOINT_CONTROLLER_REMOTE_PATH
    )
    commands = [
        # Check if host is available
        ("tiago-ping", f"ping -c1 -W2 {robot_ip}"),
        # Check if ssh keys were exchanged
        ("tiago-ssh-check-keys", f"ssh -o BatchMode=yes -o ConnectTimeout=5 {remote} exit"),
        # The spawner checks that the parameter files exist on this computer
        (
            "tiago-local-copy-params",
            " && ".join(f"cp {src} {dst}" for src, dst in files.items()),
        ),
    ]
    for src, dst in files.items():
        commands.append(
            (
                f"tiago-scp-{os.path.splitext(os.path.basename(src))[0].replace('_params', '')}",
                f"scp -q {src} {remote}:{dst}",
            )
        )
    # Controllers loaded by a previous run keep their old parameters: unload
    # them so the spawners load the new files. Ignore failures (not loaded).
    controllers = LFC_CONTROLLERS + [TOOL_JOINT_CONTROLLER]
    commands.append(
        (
            "tiago-unload-controllers",
            f"ros2 control switch_controllers --deactivate {' '.join(controllers)} "
            ">/dev/null 2>&1; "
            + "; ".join(
                f"ros2 control unload_controller {c} >/dev/null 2>&1" for c in controllers
            )
            + "; true",
        )
    )

    processes = [
        ExecuteProcess(
            name=name,
            cmd=[cmd],
            shell=True,
            output="both",
            emulate_tty=True,
            log_cmd=True,
        )
        for name, cmd in commands
    ]
    events = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=processes[i],
                on_exit=_chain_or_shutdown(
                    [processes[i + 1]] if i + 1 < len(processes) else on_done
                ),
            )
        )
        for i in range(len(processes))
    ]
    return [processes[0]] + events


def launch_setup(context: LaunchContext, *args, **kwargs) -> list[LaunchDescriptionEntity]:
    pp = _load_pylone_pose()
    px, py, pz = pp["pylone_x"], pp["pylone_y"], pp["pylone_z"]
    roll, pitch, yaw = _quat_to_rpy(pp["pylone_quat"])

    robot_ip = LaunchConfiguration("robot_ip").perform(context)
    use_gazebo = LaunchConfiguration("use_gazebo").perform(context).lower() == "true"
    smooth_with_ocp = LaunchConfiguration("smooth_with_ocp").perform(context).lower() == "true"
    use_force_feedback = LaunchConfiguration("use_force_feedback")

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
            # arm_right_7_joint is not controlled by the LFC (locked tool joint).
            "lfc_override_params_file": (
                os.path.join(
                    get_package_share_directory(PKG), "config", "lfc_override_simu_params.yaml"
                )
                if use_gazebo
                else OVERRIDE_REMOTE_PATH
            ),
        },
    )

    # Tool joint position controller, loaded inactive (the spawner waits for
    # the controller manager). On the real robot the parameter file is read by
    # the controller manager, so it is copied to the robot first.
    tool_joint_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            TOOL_JOINT_CONTROLLER,
            "--inactive",
            "--param-file",
            (
                os.path.join(
                    get_package_share_directory(PKG), "config", TOOL_JOINT_CONTROLLER_FILE
                )
                if use_gazebo
                else TOOL_JOINT_CONTROLLER_REMOTE_PATH
            ),
            "--controller-manager-timeout",
            "10000000",
        ],
        output="screen",
    )

    if robot_ip != "" and not use_gazebo:
        robot_bringup = generate_remote_setup(
            robot_ip, [tiago_robot_launch, tool_joint_controller_spawner]
        )
    else:
        robot_bringup = [tiago_robot_launch, tool_joint_controller_spawner]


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
                                [FindPackageShare(PKG), "urdf", "environment.urdf.xacro"]
                            ),
                            " with_sc:=true",
                            f" pylone_x:={px}",
                            f" pylone_y:={py}",
                            f" pylone_z:={pz}",
                            f" pylone_roll:={roll}",
                            f" pylone_pitch:={pitch}",
                            f" pylone_yaw:={yaw}",
                        ]
                    ),
                    value_type=str,
                ),
            }
        ],
    )

    # Pylone pose as a TF, read by the planner (Panda demo logic).
    qx, qy, qz, qw = pp["pylone_quat"]
    pylone_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="pylone_pose_publisher",
        arguments=[
            "--x", str(px), "--y", str(py), "--z", str(pz),
            "--qx", str(qx), "--qy", str(qy), "--qz", str(qz), "--qw", str(qw),
            "--frame-id", "base_footprint",
            "--child-frame-id", "pylone_link",
        ],
        output="screen",
    )

    agimus_controller_node = Node(
        package="agimus_controller_ros",
        executable="agimus_controller_node",
        parameters=[
            get_use_sim_time(),
            PathJoinSubstitution(
                [FindPackageShare(PKG), "config", "agimus_controller_params.yaml"]
            ),
        ],
        remappings=[
            ("robot_description_semantic", "robot_srdf_description"),
            (
                "sensor",
                PythonExpression(
                    ["'sensor_with_force' if '", use_force_feedback, "' == 'true' else 'sensor'"]
                ),
            ),
        ],
        output="screen",
    )

    force_sensor_filter_node = Node(
        package=PKG,
        executable="force_sensor_filter_node",
        name="force_sensor_filter",
        parameters=[
            get_use_sim_time(),
            PathJoinSubstitution(
                [FindPackageShare(PKG), "config", "force_sensor_filter_params.yaml"]
            ),
        ],
        output="screen",
        condition=IfCondition(use_force_feedback),
    )

    deburring_path_planner = Node(
        package=PKG,
        executable="deburring_path_planner",
        name="deburring_path_planner_node",
        output="both",
        parameters=[
            get_use_sim_time(),
            ParameterFile(
                param_file=PathJoinSubstitution(
                    [FindPackageShare(PKG), "config", "deburring_path_planner_params.yaml"]
                ),
                allow_substs=True,
            ),
            {
                "generators_params.trajectory_smoother": "ocp" if smooth_with_ocp else "none",
                "generators_params.precomputed_replay_speed_scale": ParameterValue(
                    LaunchConfiguration("precomputed_replay_speed_scale"), value_type=float
                ),
            },
        ],
        remappings=[
            # TIAGo publishes a single robot description (with the _sc capsules)
            # and a single environment description (with_sc:=true).
            ("/robot_description_with_collision", "/robot_description"),
            ("/environment_description_with_collision", "/environment_description"),
            ("/environment_description_without_collision", "/environment_description"),
        ],
    )

    spawn_pylone_node = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "pylone",
            "-string",
            Command(
                [
                    FindExecutable(name="xacro"),
                    " ",
                    PathJoinSubstitution([FindPackageShare(PKG), "urdf", "pylone.urdf.xacro"]),
                ]
            ),
            "-x", str(px), "-y", str(py), "-z", str(pz),
            "-R", str(roll), "-P", str(pitch), "-Y", str(yaw),
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_gazebo")),
    )

    return robot_bringup + [
        spawn_pylone_node,
        wait_for_non_zero_joints_node,
        environment_publisher_node,
        pylone_tf_node,
        force_sensor_filter_node,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=wait_for_non_zero_joints_node,
                # Only on success: do not start the MPC while shutting down.
                on_exit=lambda event, _context: (
                    [agimus_controller_node, deburring_path_planner]
                    if event.returncode == 0
                    else []
                ),
            )
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_force_feedback",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "Launch the force sensor filter (right arm F/T sensor -> world "
                    "aligned wrench + contact detection) and remap "
                    "agimus_controller_node's 'sensor' input to 'sensor_with_force'."
                ),
            ),
            DeclareLaunchArgument(
                "smooth_with_ocp",
                default_value="false",
                choices=["true", "false"],
                description="Whether to optimize HPP trajectories with an OCP.",
            ),
            DeclareLaunchArgument(
                "use_viser",
                default_value="false",
                choices=["true", "false"],
                description="Start a Viser viewer looping the last planned HPP path.",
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
        + generate_default_tiago_pro_args()
        + [OpaqueFunction(function=launch_setup)]
    )
