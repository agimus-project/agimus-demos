import math
import os
from datetime import datetime

import yaml
from agimus_demos_common.launch_utils import (
    generate_default_tiago_pro_args,
    generate_include_launch,
    get_use_sim_time,
)
from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare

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
)

PKG = "agimus_demo_07_tiago_pro_deburring_ported"
ROBOT_USER = "pal"
LFC_CONTROLLERS = ["linear_feedback_controller", "joint_state_estimator"]

# Paths on the robot of the parameter files read by its controller manager.
# As in the panda demo (franka_remote_hardware.launch.py), the files are sent
# directly to these paths with scp and the spawners run on the robot.
REMOTE_LFC_PARAMS = {
    "joint_state_estimator_params.yaml": "/tmp/joint_state_estimator_params.yaml",
    "linear_feedback_controller_params.yaml": "/tmp/linear_feedback_controller_params.yaml",
}
SPAWNER_ARGS = "--inactive --controller-manager-timeout 10000000"

# Hardware configuration of the TIAGo Pro, given to the robot bringup.
ROBOT_CONFIG = {
    "end_effector_right": "pal-atc",
    "end_effector_left": "pal-pro-gripper",
    "ft_sensor_right": "ati",
}


def config_file(name: str) -> str:
    return os.path.join(get_package_share_directory(PKG), "config", name)


def load_pylone_pose() -> dict:
    with open(config_file("pylone_pose.yaml")) as f:
        pose = yaml.safe_load(f)
    pose.setdefault("pylone_quat", [0.0, 0.0, 0.0, 1.0])
    return pose


def quat_to_rpy(q: list[float]) -> tuple[float, float, float]:
    qx, qy, qz, qw = q
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def generate_description_publishers(name_suffix: str = "") -> list[Node]:
    """Publisher of the environment description. Started by both
    bringup.launch.py and planner.launch.py, so that the planner gets it
    even when the bringup is not reachable. `name_suffix` keeps the node names
    unique when both launch files run.

    The environment / pylone static TFs are disabled: the pylone pose is
    hardcoded in the planner (PYLONE_POSE_XYZQUAT in
    deburring_path_planner.py, same values as config/pylone_pose.yaml), which
    no longer looks it up from TF."""
    pylone_pose = load_pylone_pose()
    px, py, pz = (
        pylone_pose["pylone_x"],
        pylone_pose["pylone_y"],
        pylone_pose["pylone_z"],
    )
    qx, qy, qz, qw = pylone_pose["pylone_quat"]
    roll, pitch, yaw = quat_to_rpy(pylone_pose["pylone_quat"])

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
        name="environment_publisher" + name_suffix,
        parameters=[
            get_use_sim_time(),
            {
                "robot_description": environment_description,
                "frame_prefix": "environment_2/",
            },
        ],
        remappings=[("robot_description", "environment_description")],
        output="screen",
    )
    environment_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="environment_world_publisher" + name_suffix,
        arguments=[
            "--frame-id",
            "base_footprint",
            "--child-frame-id",
            "environment_2/world",
        ],
        output="screen",
    )

    pylone_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="pylone_pose_publisher" + name_suffix,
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

    return [
        environment_publisher_node,
        # Disabled, the pylone pose is hardcoded in the planner. Without
        # environment_tf_node, RViz cannot place the `environment/` frames.
        # environment_tf_node,
        # pylone_tf_node,
    ]


def generate_rosbag_recorder(context: LaunchContext) -> list[LaunchDescriptionEntity]:
    """Records the topics of scripts/record_rosbag.sh from the start of the
    launch, so that controller activation and MPC start are in the bag."""
    if LaunchConfiguration("record_rosbag").perform(context).lower() != "true":
        return []
    # Relative paths are relative to the directory the launch was run from.
    rosbag_dir = os.path.abspath(
        os.path.expanduser(LaunchConfiguration("rosbag_dir").perform(context))
    )
    os.makedirs(rosbag_dir, exist_ok=True)
    output = os.path.join(
        rosbag_dir, f"deburring_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    )
    script = os.path.join(get_package_prefix(PKG), "lib", PKG, "record_rosbag.sh")
    profile = LaunchConfiguration("rosbag_profile").perform(context)
    profile_args = ["--light"] if profile == "light" else []
    return [
        LogInfo(msg=f"Recording a rosbag ({profile}) to '{output}'."),
        ExecuteProcess(
            name="record_rosbag",
            cmd=[script, *profile_args, output],
            output="screen",
            # Gives the recorder time to close the bag on Ctrl-C.
            sigterm_timeout="10",
        ),
    ]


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
    """Copies the LFC parameters to the robot, spawns the LFC controllers
    (inactive) on the robot, then starts `on_done`. Every step starts once the
    previous one succeeded.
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
    # not loaded and are ignored. arm_right_7_joint_position_controller was
    # spawned by previous versions of this demo, unload it as well so that it
    # cannot claim the tool joint.
    controllers = LFC_CONTROLLERS + ["arm_right_7_joint_position_controller"]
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
    # Same LFC / JSE parameters as the fixed demo: the common files only.
    lfc_param_files = list(REMOTE_LFC_PARAMS.values())
    spawner = " ".join(
        ["ros2 run controller_manager spawner", *LFC_CONTROLLERS, SPAWNER_ARGS]
        + [f"--param-file {f}" for f in lfc_param_files]
    )
    # Interactive shell to source the ROS environment of the robot.
    commands.append(("tiago-spawn-lfc", f"ssh {remote} \"bash -ic '{spawner}'\""))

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
    launch_planner = (
        LaunchConfiguration("launch_planner").perform(context).lower() == "true"
    )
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
            # LFC / JSE parameters: the common files, as in the fixed demo.
            # On the real robot the LFC is spawned on the robot, see
            # generate_remote_setup().
            "launch_lfc": str(use_gazebo),
            # With launch_planner:=false, RViz is started by planner.launch.py.
            "use_rviz": (
                LaunchConfiguration("use_rviz") if launch_planner else "false"
            ),
        },
    )

    if use_gazebo:
        robot_bringup = [tiago_robot_launch]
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
        # The robot state comes directly from the LFC (`sensor`), the measured
        # force from force_sensor_filter (`wrench`, only published with
        # use_force_feedback:=true; without it x0.f is zero).
        remappings=[
            ("robot_description_semantic", "robot_srdf_description"),
            ("wrench", "/force_sensor_filter/wrench"),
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
        # Publishes the measured force (~/wrench) of agimus_controller_node.
        # It no longer subscribes to the 1 kHz /sensor of the LFC.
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
        # Single robot and environment descriptions: the `/robot_description`
        # published by the robot is used for both the HPP and the OCP models.
        remappings=[
            ("/robot_description_with_collision", "/robot_description"),
            ("/environment_description_with_collision", "/environment_description"),
            ("/environment_description_without_collision", "/environment_description"),
        ]
        + joint_states_remap,
        # Set launch_planner:=false to run it from planner.launch.py instead.
        condition=IfCondition(LaunchConfiguration("launch_planner")),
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

    return (
        generate_rosbag_recorder(context)
        + robot_bringup
        + [
            spawn_pylone_node,
            wait_for_non_zero_joints_node,
            *generate_description_publishers(),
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
    )


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "use_force_feedback",
            default_value="true",
            description="Whether to launch the force sensor filter, whose "
            "~/wrench is the measured force of the MPC (x0.f). Without it x0.f "
            "is zero. The contact regime of the MPC follows the force weights "
            "of the reference either way.",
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
            "launch_planner",
            default_value="true",
            description="Whether to launch the deburring path planner. Set to "
            "false to run it separately with planner.launch.py, which then also "
            "starts RViz (use_rviz is ignored here).",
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
            "record_rosbag",
            default_value="true",
            description="Whether to record the topics of scripts/record_rosbag.sh "
            "(MPC, LFC, force sensor, joint states, diagnostics, logs) from the "
            "start of the launch.",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "rosbag_profile",
            default_value="light",
            description="'light': only the topics published on this computer or "
            "at low rate by the robot (MPC, control, measured state at MPC rate, "
            "joint states, diagnostics, logs). 'full': also the 1 kHz robot topics "
            "(/sensor, /lfc_debug, F/T wrench, ...): subscribing to them from this "
            "computer loads the real time loop of the LFC on the robot.",
            choices=["light", "full"],
        ),
        DeclareLaunchArgument(
            "rosbag_dir",
            default_value="src/rosbags",
            description="Directory of the recorded rosbags, one "
            "deburring_<date>_<time> bag per launch. Relative to the directory "
            "the launch was run from (the workspace root: <ws>/src/rosbags).",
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
