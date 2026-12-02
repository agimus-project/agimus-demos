import math
import os
import tempfile
from pathlib import Path

import yaml
from agimus_demos_common.launch_utils import (
    generate_default_tiago_pro_args,
    generate_include_launch,
    get_use_sim_time,
)
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch_pal import calibration_utils
from launch_param_builder import load_xacro

from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_entity import LaunchDescriptionEntity
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)

PKG = "agimus_demo_07_tiago_pro_deburring_ported"
ROBOT_USER = "pal"
LFC_CONTROLLERS = ["linear_feedback_controller", "joint_state_estimator"]
TOOL_JOINT_CONTROLLER = "arm_right_7_joint_position_controller"

# Paths on the robot of the parameter files read by its controller manager.
# As in the panda demo (franka_remote_hardware.launch.py), the files are sent
# directly to these paths with scp and the spawners run on the robot.
REMOTE_LFC_PARAMS = {
    "joint_state_estimator_params.yaml": "/tmp/joint_state_estimator_params.yaml",
    "linear_feedback_controller_params.yaml": "/tmp/linear_feedback_controller_params.yaml",
}
REMOTE_LFC_OVERRIDE = f"/tmp/{PKG}_lfc_override_params.yaml"
REMOTE_TOOL_JOINT_CONTROLLER_PARAMS = f"/tmp/{PKG}_{TOOL_JOINT_CONTROLLER}.yaml"
SPAWNER_ARGS = "--inactive --controller-manager-timeout 10000000"

# Hardware configuration of the TIAGo Pro, given both to the robot bringup and
# to the robot description built by this launch file.
ROBOT_CONFIG = {
    "end_effector_right": "pal-atc",
    "end_effector_left": "pal-pro-gripper",
    "ft_sensor_right": "ati",
}
# Robot description with the collision capsules (`with_sc:=true`) used by the
# MPC and the planner. Published by this launch file instead of relying on the
# `/robot_description` of the robot, which on hardware comes from the packages
# installed on the robot and lacks the capsules of this workspace.
ROBOT_DESCRIPTION_TOPIC = "/robot_description_with_collision"


def config_file(name: str) -> str:
    return os.path.join(get_package_share_directory(PKG), "config", name)


def load_pylone_pose() -> dict:
    with open(config_file("pylone_pose.yaml")) as f:
        pose = yaml.safe_load(f)
    pose.setdefault("pylone_quat", [0.0, 0.0, 0.0, 1.0])
    return pose


def build_robot_description() -> str:
    """Builds the TIAGo Pro URDF with the collision capsules, the same way as
    `tiago_pro_description/launch/robot_state_publisher.launch.py`, including
    its URDF calibration."""
    share = Path(get_package_share_directory("tiago_pro_description"))
    # `tiago_pro_head_description` defaults `camera_model` to `realsense-d435i`
    # but ships no `realsense-d435i_cover_link.stl`, so Pinocchio fails to load
    # the visual geometry. The d435 macro defines the same links and frames.
    xacro_args = {**ROBOT_CONFIG, "with_sc": "true", "camera_model": "realsense-d435"}
    with tempfile.TemporaryDirectory() as calibration_dir:
        xacro_args.update(
            calibration_utils.apply_urdf_calibration(
                share / "urdf" / "calibration", Path(calibration_dir)
            )
        )
        return load_xacro(share / "robots" / "tiago_pro.urdf.xacro", xacro_args)


def quat_to_rpy(q: list[float]) -> tuple[float, float, float]:
    qx, qy, qz, qw = q
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def run_next_or_shutdown(next_actions: list[LaunchDescriptionEntity]):
    def on_exit(event, _context):
        if event.returncode == 0:
            return next_actions
        return [
            LogInfo(msg=f"'{event.action.name}' failed (code {event.returncode})."),
            Shutdown(reason=f"Remote setup step '{event.action.name}' failed."),
        ]

    return on_exit


def generate_remote_setup(
    robot_ip: str, on_done: list[LaunchDescriptionEntity]
) -> list[LaunchDescriptionEntity]:
    """Copies the LFC and tool joint controller parameters to the robot, spawns
    these controllers (inactive) on the robot, then starts `on_done`. Every
    step starts once the previous one succeeded.
    Assumes ssh keys are exchanged with `pal@<robot_ip>`.
    """
    remote = f"{ROBOT_USER}@{robot_ip}"
    common_config_dir = os.path.join(
        get_package_share_directory("agimus_demos_common"), "config", "tiago_pro"
    )
    files = {
        os.path.join(common_config_dir, name): dst
        for name, dst in REMOTE_LFC_PARAMS.items()
    }
    files[config_file("lfc_override_params.yaml")] = REMOTE_LFC_OVERRIDE
    files[config_file(f"{TOOL_JOINT_CONTROLLER}.yaml")] = (
        REMOTE_TOOL_JOINT_CONTROLLER_PARAMS
    )

    commands = [
        ("tiago-ping", f"ping -c1 -W2 {robot_ip}"),
        (
            "tiago-ssh-check-keys",
            f"ssh -o BatchMode=yes -o ConnectTimeout=5 {remote} exit",
        ),
    ]
    for src, dst in files.items():
        file_name = os.path.splitext(os.path.basename(src))[0].replace("_params", "")
        commands.append((f"tiago-scp-{file_name}", f"scp -q {src} {remote}:{dst}"))

    # Controllers loaded by a previous run keep their old parameters. Unload
    # them so that the spawners load the new files. Failures mean they were
    # not loaded and are ignored.
    controllers = LFC_CONTROLLERS + [TOOL_JOINT_CONTROLLER]
    unload = [f"ros2 control switch_controllers --deactivate {' '.join(controllers)}"]
    unload += [f"ros2 control unload_controller {c}" for c in controllers]
    commands.append(
        (
            "tiago-unload-controllers",
            "; ".join(f"{cmd} >/dev/null 2>&1" for cmd in unload) + "; true",
        )
    )

    # The spawners run on the robot: the parameter files only exist there
    # (the spawner checks that they exist on the computer it runs on).
    lfc_param_files = list(REMOTE_LFC_PARAMS.values()) + [REMOTE_LFC_OVERRIDE]
    spawners = {
        "tiago-spawn-lfc": (LFC_CONTROLLERS, lfc_param_files),
        "tiago-spawn-tool-joint-controller": (
            [TOOL_JOINT_CONTROLLER],
            [REMOTE_TOOL_JOINT_CONTROLLER_PARAMS],
        ),
    }
    for name, (names, param_files) in spawners.items():
        spawner = " ".join(
            ["ros2 run controller_manager spawner", *names, SPAWNER_ARGS]
            + [f"--param-file {f}" for f in param_files]
        )
        # Interactive shell to source the ROS environment of the robot.
        commands.append((name, f"ssh {remote} \"bash -ic '{spawner}'\""))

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
    next_actions = [[process] for process in processes[1:]] + [on_done]
    return [processes[0]] + [
        RegisterEventHandler(
            OnProcessExit(
                target_action=process,
                on_exit=run_next_or_shutdown(actions),
            )
        )
        for process, actions in zip(processes, next_actions)
    ]


def launch_setup(
    context: LaunchContext, *args, **kwargs
) -> list[LaunchDescriptionEntity]:
    robot_ip = LaunchConfiguration("robot_ip").perform(context)
    use_gazebo = LaunchConfiguration("use_gazebo").perform(context).lower() == "true"
    smooth_with_ocp = (
        LaunchConfiguration("smooth_with_ocp").perform(context).lower() == "true"
    )
    use_force_feedback = LaunchConfiguration("use_force_feedback")
    precomputed_replay_speed_scale = LaunchConfiguration(
        "precomputed_replay_speed_scale"
    )

    pylone_pose = load_pylone_pose()
    px, py, pz = (
        pylone_pose["pylone_x"],
        pylone_pose["pylone_y"],
        pylone_pose["pylone_z"],
    )
    qx, qy, qz, qw = pylone_pose["pylone_quat"]
    roll, pitch, yaw = quat_to_rpy(pylone_pose["pylone_quat"])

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

    plotjuggler_config_path = PathJoinSubstitution(
        [FindPackageShare(PKG), "plotjuggler", "plotjuggler_view.xml"]
    )

    tiago_robot_launch = generate_include_launch(
        "tiago_pro_common.launch.py",
        extra_launch_arguments={
            "tuck_arm": "False",
            **ROBOT_CONFIG,
            "plotjuggler_config_path": plotjuggler_config_path,
            # Removes arm_right_7_joint from the joints controlled by the LFC.
            "lfc_override_params_file": config_file("lfc_override_simu_params.yaml"),
            # On the real robot the LFC is spawned on the robot, see
            # generate_remote_setup().
            "launch_lfc": str(use_gazebo),
        },
    )

    # Holds the tool joint. Activated by the sequencer together with the LFC.
    # On the real robot it is spawned on the robot, see generate_remote_setup().
    tool_joint_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            TOOL_JOINT_CONTROLLER,
            *SPAWNER_ARGS.split(),
            "--param-file",
            config_file(f"{TOOL_JOINT_CONTROLLER}_simu.yaml"),
        ],
        output="screen",
    )

    if use_gazebo:
        robot_bringup = [tiago_robot_launch, tool_joint_controller_spawner]
    elif robot_ip == "":
        raise RuntimeError("`robot_ip` is required with `use_gazebo:=false`.")
    else:
        robot_bringup = generate_remote_setup(robot_ip, [tiago_robot_launch])

    wait_for_non_zero_joints_node = Node(
        package="agimus_demos_common",
        executable="wait_for_non_zero_joints_node",
        parameters=[get_use_sim_time()],
        output="screen",
    )

    robot_description_publisher_node = Node(
        package="agimus_demos_common",
        executable="string_publisher",
        name="robot_description_with_collision_publisher",
        parameters=[
            {
                "topic_name": ROBOT_DESCRIPTION_TOPIC,
                "string_value": ParameterValue(
                    build_robot_description(), value_type=str
                ),
            }
        ],
        output="screen",
    )

    environment_description = ParameterValue(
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
    )
    # The `environment/` TF prefix is used by RViz to display the pylone.
    environment_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="environment_publisher",
        parameters=[
            get_use_sim_time(),
            {
                "robot_description": environment_description,
                "frame_prefix": "environment/",
            },
        ],
        remappings=[("robot_description", "environment_description")],
        output="screen",
    )
    environment_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="environment_world_publisher",
        arguments=[
            "--frame-id",
            "base_footprint",
            "--child-frame-id",
            "environment/world",
        ],
        output="screen",
    )

    pylone_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="pylone_pose_publisher",
        arguments=[
            "--x",
            str(px),
            "--y",
            str(py),
            "--z",
            str(pz),
            "--qx",
            str(qx),
            "--qy",
            str(qy),
            "--qz",
            str(qz),
            "--qw",
            str(qw),
            "--frame-id",
            "base_footprint",
            "--child-frame-id",
            "pylone_link",
        ],
        output="screen",
    )

    def simu_params(name: str) -> list[str]:
        """Simulation override of `<name>_params.yaml`, loaded after it."""
        return [config_file(f"{name}_simu_params.yaml")] if use_gazebo else []

    agimus_controller_node = Node(
        package="agimus_controller_ros",
        executable="agimus_controller_node",
        parameters=[
            get_use_sim_time(),
            config_file("agimus_controller_params.yaml"),
            *simu_params("agimus_controller"),
            # Collision window of the controller (port 8081), the planner opens
            # the one of the OCP smoother (8082).
            {
                "collision_viser.enabled": ParameterValue(
                    LaunchConfiguration("use_collision_viser"), value_type=bool
                ),
                "collision_viser.port": 8081,
            },
        ],
        remappings=[
            ("/robot_description", ROBOT_DESCRIPTION_TOPIC),
            ("robot_description_semantic", "robot_srdf_description"),
            (
                "sensor",
                PythonExpression(
                    [
                        "'sensor_with_force' if '",
                        use_force_feedback,
                        "' == 'true' else 'sensor'",
                    ]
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
            config_file("force_sensor_filter_params.yaml"),
            *simu_params("force_sensor_filter"),
        ],
        remappings=joint_states_remap,
        output="screen",
    )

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
            *simu_params("deburring_path_planner"),
            {
                "generators_params.trajectory_smoother": (
                    "ocp" if smooth_with_ocp else "none"
                ),
                "generators_params.precomputed_replay_speed_scale": ParameterValue(
                    precomputed_replay_speed_scale, value_type=float
                ),
            },
        ],
        # Single robot and environment descriptions, both with collision
        # capsules.
        remappings=[
            ("/robot_description", ROBOT_DESCRIPTION_TOPIC),
            ("/environment_description_with_collision", "/environment_description"),
            ("/environment_description_without_collision", "/environment_description"),
        ]
        + joint_states_remap,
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
            str(px),
            "-y",
            str(py),
            "-z",
            str(pz),
            "-R",
            str(roll),
            "-P",
            str(pitch),
            "-Y",
            str(yaw),
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_gazebo")),
    )

    return robot_bringup + [
        spawn_pylone_node,
        wait_for_non_zero_joints_node,
        robot_description_publisher_node,
        environment_publisher_node,
        environment_tf_node,
        pylone_tf_node,
        force_sensor_filter_node,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=wait_for_non_zero_joints_node,
                # Do not start the MPC if the launch is shutting down.
                on_exit=lambda event, _context: (
                    [agimus_controller_node, deburring_path_planner]
                    if event.returncode == 0
                    else []
                ),
            )
        ),
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "use_force_feedback",
            default_value="true",
            description="Whether to feed the MPC with the filtered force "
            "measurement (sensor_with_force) instead of the raw robot state.",
            choices=["true", "false"],
        ),
        # Has to be declared before generate_default_tiago_pro_args(), the
        # first declaration sets the default value.
        DeclareLaunchArgument(
            "rviz_config_path",
            default_value=PathJoinSubstitution(
                [FindPackageShare(PKG), "rviz", "tiago_pro_deburring.rviz"]
            ),
            description="Path to RViz configuration file",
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
            description="Whether to open the Viser windows of the collision models "
            "and pairs of agimus_controller (port 8081, measured state) and of the "
            "OCP smoother of the planner (port 8082, last planned path).",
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
        declared_arguments
        + generate_default_tiago_pro_args()
        + [OpaqueFunction(function=launch_setup)]
    )
