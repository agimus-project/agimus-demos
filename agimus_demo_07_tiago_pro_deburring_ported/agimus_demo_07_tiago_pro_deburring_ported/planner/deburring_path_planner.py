"""Deburring path planner node for TIAGo Pro (fixed base, right arm).

Port of agimus_demo_07_deburring/planner/deburring_path_planner.py (Panda).
Same logic: `DeburringPlanner` action server, internal trajectory buffer
streamed to the MPC only while the controller buffer is not full, gain
scheduling between stages, pause / cancel, RViz markers and precomputed
trajectories. Differences:

* free motions are planned with HPP through the pyhpp API (TiagoHPPPlanner),
* the robot model is reduced to the moving joints (TIAGo URDF is whole body),
* the MPC is agimus_controller_node: MpcInput messages are published one by
  one on `/mpc_input` with a monotonically increasing id (the controller uses
  `id * dt` as trajectory time and clears its buffer when ids go back), and
  flow control uses `/mpc_buffer_size` (std_msgs/Int32),
* the tool joint (arm_right_7_joint) is locked in HPP, in the MPC (not an LFC
  moving joint) and in the planner, the deburring tool is a spindle commanded
  on `/<spindle.controller>/commands` during the deburring stage,
* every trajectory point carries a (possibly zero) world aligned force on the
  measurement frame, required by the soft contact OCP,
* handle name `tuck` plans a free motion to the `tuck.right_arm` configuration.
"""

import copy
import pickle
import threading
import time
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import numpy as np
import numpy.typing as npt
import pinocchio as pin

from agimus_demo_07_tiago_pro_deburring_ported.env_paths import (
    setup_extra_python_paths,
)

setup_extra_python_paths()

import rclpy  # noqa: E402
from agimus_controller.trajectory import (  # noqa: E402
    TrajectoryPoint,
    TrajectoryPointWeights,
    WeightedTrajectoryPoint,
    interpolate_weights,
)
from agimus_controller_ros.ros_utils import weighted_traj_point_to_mpc_msg  # noqa: E402
from agimus_msgs.action import DeburringPlanner  # noqa: E402
from agimus_msgs.msg import MpcInput  # noqa: E402
from control_msgs.msg import DynamicJointState  # noqa: E402
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3  # noqa: E402
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.exceptions import ParameterException  # noqa: E402
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import ColorRGBA, Float64MultiArray, Header, Int32, String  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402
from tf2_ros import TransformException  # noqa: E402
from tf2_ros.buffer import Buffer  # noqa: E402
from tf2_ros.transform_listener import TransformListener  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

from agimus_demo_07_deburring.planner.trajecory_smoothers.basic_interpolation import (  # noqa: E402
    BasicInterpolationSmoother,
)

from agimus_demo_07_tiago_pro_deburring_ported.deburring_path_planner_parameters import (  # noqa: E402
    deburring_path_planner,
)
from agimus_demo_07_tiago_pro_deburring_ported.planner.trajectory_generators.grasp_trajectory import (  # noqa: E402
    TiagoGraspPathGenerator,
)
from agimus_demo_07_tiago_pro_deburring_ported.planner.trajectory_generators.metal_deburring_trajectory import (  # noqa: E402
    TiagoMetalDeburringPathGenerator,
)
from agimus_demo_07_tiago_pro_deburring_ported.planner.trajectory_generators.utils import (  # noqa: E402
    ArmIK,
    build_reduced_model,
    handle_targets,
    interpolate_se3,
)

TUCK_HANDLE = "tuck"
STAGE_FREE = "follow_joint_trajectory"
STAGE_INSERT = "insert_retract_tool"
STAGE_CONTACT = "deburring_motion"
# Maximum distance [m] between the grasp found by HPP and the handle pose
# computed from the SRDF before the planner refuses to insert.
MAX_GRASP_MISMATCH = 0.005


def _latched_qos() -> QoSProfile:
    return QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )


class DeburringPathPlanner(Node):
    def __init__(self):
        super().__init__("deburring_path_planner")

        try:
            self._param_listener = deburring_path_planner.ParamListener(self)
            self._params = self._param_listener.get_params()
        except Exception as e:
            self.get_logger().error(str(e))
            raise e

        self._robot_model: pin.Model | None = None
        self._robot_data: pin.Data | None = None
        self._robot_description: str | None = None
        self._robot_description_sc: str | None = None
        self._environment_description: str | None = None
        self._environment_description_sc: str | None = None
        self._tool_frame_id_name: str = self._params.tool_frame_id
        self._tool_frame_id_pin_frame: int | None = None
        self._joint_states: DynamicJointState | None = None
        self._marker_base: Marker | None = None
        self._buffer_size: int | None = None
        self._path_generators_initialized = False
        self._moving_joints = list(self._params.moving_joints)
        self._nv = len(self._moving_joints)
        self._nq = len(self._moving_joints)
        self._T_pylone: pin.SE3 | None = None
        self._buffer_len: int | None = None
        self._last_handle = "none"
        self._next_mpc_input_id = 0
        self._last_published: WeightedTrajectoryPoint | None = None
        self._spindle_timers: list[threading.Timer] = []
        # Rotation used as a conversion between HPP handles and the tool frame
        self._R_insert = pin.SE3(
            pin.rpy.rpyToMatrix(np.array(self._params.hpp_handle_to_ee_rot)),
            np.array(self._params.tool_offset_correction),
        )
        self._ik: ArmIK | None = None
        self._hpp_generator = None

        self._path_generators = {
            name: {"generator": None, "weights": None}
            for name in (STAGE_FREE, STAGE_INSERT, STAGE_CONTACT)
        }

        self._use_precomputed_trajectories = (
            self._params.generators_params.use_precomputed_trajectories
        )
        if self._use_precomputed_trajectories:
            self._trajectories_folder = Path(
                self._params.generators_params.precomputed_trajectories_path
            )
            if not self._trajectories_folder.is_dir():
                e = ParameterException(
                    f"Folder '{self._trajectories_folder.as_posix()}' "
                    "containing precomputed trajectories does not exist. ",
                    ("generators_params.precomputed_trajectories_path"),
                )
                self.get_logger().error(str(e))
                raise e
        else:
            self._trajectories_folder = None

        # Handles of the deburred object (Panda demo logic, generic for any hole)
        tree = ET.parse(self._params.handles_srdf_path)
        self._handles = {}
        for handle in tree.getroot().findall("handle"):
            pos = handle.find("position")
            clearance = float(handle.get("clearance"))
            # The SRDF stores rounded quaternions (e.g. 0.707, 0.707), which
            # pin.XYZQUATToSE3 does not normalize: normalize explicitly.
            quat = np.fromstring(pos.get("xyzw"), count=4, sep=" ")
            pose = pin.XYZQUATToSE3(
                np.concatenate(
                    (
                        np.fromstring(pos.get("xyz"), count=3, sep=" "),
                        quat / np.linalg.norm(quat),
                    ),
                )
            )
            self._handles[handle.get("name")] = {"pose": pose, "clearance": clearance}

        self._node_initialized = False
        self._waiting_for_planner = False
        self._execution_paused = False
        self._trajectory_buffer_lock = threading.Lock()
        self._trajectory_buffer = deque()

        self._update_params(first_call=True)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Subscribers
        self._robot_description_sub = self.create_subscription(
            String, "/robot_description", self._robot_description_cb, _latched_qos()
        )
        self._robot_description_sc_sub = self.create_subscription(
            String,
            "/robot_description_with_collision",
            self._robot_description_sc_cb,
            _latched_qos(),
        )
        self._environment_description_sub = self.create_subscription(
            String,
            "/environment_description_without_collision",
            self._environment_description_cb,
            _latched_qos(),
        )
        self._environment_description_sc_sub = self.create_subscription(
            String,
            "/environment_description_with_collision",
            self._environment_description_sc_cb,
            _latched_qos(),
        )
        self._joint_states_sub = self.create_subscription(
            DynamicJointState,
            "/joint_torque_state_broadcaster/dynamic_joint_states",
            self._joint_state_cb,
            10,
        )
        self._buffer_size_sub = self.create_subscription(
            Int32, "/mpc_buffer_size", self._buffer_size_cb, 10
        )

        # Publishers
        self._mpc_input_pub = self.create_publisher(
            MpcInput,
            "/mpc_input",
            qos_profile=QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self._spindle_pub = self.create_publisher(
            Float64MultiArray, f"/{self._params.spindle.controller}/commands", 10
        )

        if self._params.visualization.publish_path:
            self._path_publisher = self.create_publisher(MarkerArray, "hpp_path", 10)
            self._mpc_target_pose = self.create_publisher(PoseStamped, "target_pose", 10)
        else:
            self._path_publisher = None
            self._mpc_target_pose = None

        # Actions
        self._action_server = ActionServer(
            self,
            DeburringPlanner,
            "~/plan_deburring",
            execute_callback=self._planner_cb,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=ReentrantCallbackGroup(),
        )
        self._set_execution_paused_srv = self.create_service(
            SetBool, "~/set_execution_paused", self._set_execution_paused_cb
        )

        self._initialization_watchdog = self.create_timer(
            1.0 / self._params.rate, self._initialization_watchdog_cb
        )
        self._mpc_input_publisher_timer = self.create_timer(
            self._params.ocp_dt * 10.0, self._publish_mpc_input_cb
        )

        self.get_logger().info("Node initialized!")

    # ── Parameters ───────────────────────────────────────────────────────────

    def _update_params(self, first_call: bool = False) -> None:
        if not (first_call or self._param_listener.is_old(self._params)):
            return
        if not first_call:
            self._param_listener.refresh_dynamic_parameters()
            self._params = self._param_listener.get_params()

        if len(self._params.tuck.right_arm) != self._nq:
            e = ParameterException(
                f"Param 'tuck.right_arm' has {len(self._params.tuck.right_arm)} "
                f"elements while {self._nq} expected!",
                ("tuck.right_arm",),
            )
            self.get_logger().error(str(e))
            raise e

        for weights_group in self._path_generators.keys():
            stage_weights = getattr(self._params.weights, weights_group)
            for param_name in (
                "w_robot_configuration",
                "w_robot_velocity",
                "w_robot_acceleration",
                "w_robot_effort",
            ):
                param_len = len(getattr(stage_weights, param_name))
                if param_len != self._nq:
                    e = ParameterException(
                        f"Param 'weights.{weights_group}.{param_name}' has {param_len} "
                        f"elements while {self._nq} expected!",
                        (f"weights.{weights_group}.{param_name}",),
                    )
                    self.get_logger().error(str(e))
                    raise e
            self._path_generators[weights_group]["weights"] = TrajectoryPointWeights(
                w_robot_configuration=np.array(stage_weights.w_robot_configuration),
                w_robot_velocity=np.array(stage_weights.w_robot_velocity),
                w_robot_acceleration=np.array(stage_weights.w_robot_acceleration),
                w_robot_effort=np.array(stage_weights.w_robot_effort),
                w_end_effector_poses={
                    self._tool_frame_id_name: np.concatenate(
                        (
                            np.asarray(stage_weights.w_frame_translation),
                            np.asarray(stage_weights.w_frame_rotation),
                        )
                    )
                },
                w_end_effector_velocities={},
                w_forces={
                    self._params.measurement_frame_id: np.concatenate(
                        (np.array(stage_weights.w_desired_force), np.zeros(3))
                    )
                },
                w_collision_avoidance=stage_weights.w_collision_avoidance,
                # The nullspace cost of the fixed demo is not used.
                w_nullspace_pos=0.0,
            )

        scale = self._params.visualization.marker_size
        self._marker_base = Marker(
            header=Header(frame_id=self._params.world_frame_id),
            ns="hpp_path",
            type=Marker.SPHERE,
            action=Marker.ADD,
            scale=Vector3(x=scale, y=scale, z=scale),
            color=ColorRGBA(**dict(zip("rgba", self._params.visualization.marker_color))),
            lifetime=Duration(seconds=self._params.rate * 1.25).to_msg(),
        )

    # ── Subscriptions ────────────────────────────────────────────────────────

    def _robot_description_cb(self, msg: String) -> None:
        if self._robot_model is not None:
            return
        self._robot_description = msg.data
        locked = dict(zip(self._params.locked_joints.names, self._params.locked_joints.values))
        locked.pop("", None)
        # Reduce the whole body model to the moving joints. Other joints are
        # locked at the same values as in HPP (`locked_joints`, else neutral).
        model = build_reduced_model(self._robot_description, self._moving_joints, locked)
        self._robot_model = model
        self._robot_data = model.createData()
        self._tool_frame_id_pin_frame = model.getFrameId(self._tool_frame_id_name)

    def _robot_description_sc_cb(self, msg: String) -> None:
        self._robot_description_sc = msg.data

    def _environment_description_cb(self, msg: String) -> None:
        self._environment_description = msg.data

    def _environment_description_sc_cb(self, msg: String) -> None:
        self._environment_description_sc = msg.data

    def _joint_state_cb(self, msg: DynamicJointState) -> None:
        self._joint_states = msg

    def _buffer_size_cb(self, msg: Int32) -> None:
        self._buffer_size = msg.data

    def _get_remapped_joints(self) -> npt.ArrayLike:
        """Moving joint positions, preferring absolute_position (output shaft
        encoder) over position, as in the fixed TIAGo demo."""
        msg = self._joint_states
        q = np.zeros(self._nq)
        for i, name in enumerate(self._moving_joints):
            try:
                j = msg.joint_names.index(name)
            except ValueError as e:
                raise RuntimeError(f"Joint '{name}' missing in joint states.") from e
            iv = msg.interface_values[j]
            imap = dict(zip(iv.interface_names, iv.values))
            q[i] = imap.get("absolute_position", imap.get("position", 0.0))
        return q

    # ── Trajectory helpers ───────────────────────────────────────────────────

    def _create_trajectory_point(
        self,
        i: int,
        q: npt.ArrayLike,
        dq: npt.ArrayLike | None = None,
        ee_pose: pin.SE3 | None = None,
    ) -> TrajectoryPoint:
        if ee_pose is None:
            pin.framesForwardKinematics(self._robot_model, self._robot_data, q)
            ee_pose = copy.copy(self._robot_data.oMf[self._tool_frame_id_pin_frame])
        if dq is None:
            dq = np.zeros_like(q)
        return TrajectoryPoint(
            id=i,
            time_ns=0,
            robot_configuration=q,
            robot_velocity=dq,
            robot_acceleration=np.zeros(self._nv),
            robot_effort=np.zeros(self._nv),
            forces={self._params.measurement_frame_id: pin.Force.Zero()},
            end_effector_poses={self._tool_frame_id_name: ee_pose},
        )

    def _create_pose_transition_points(
        self,
        start_point: TrajectoryPoint,
        end_point: TrajectoryPoint,
        generator_name: str,
    ) -> list[TrajectoryPoint]:
        start_pose = start_point.end_effector_poses[self._tool_frame_id_name]
        end_pose = end_point.end_effector_poses[self._tool_frame_id_name]

        q_start = np.asarray(start_point.robot_configuration)
        q_end = np.asarray(end_point.robot_configuration)

        dt = self._params.ocp_dt
        joint_lim = np.asarray(self._params.max_joint_velocity)
        joint_time = float(np.max(np.abs(q_end - q_start) / joint_lim))

        delta_pose = start_pose.inverse() * end_pose
        trans_dist = np.linalg.norm(delta_pose.translation)
        rot_dist = np.linalg.norm(pin.log3(delta_pose.rotation))

        linear_vel = np.inf
        if generator_name == STAGE_INSERT:
            linear_vel = max(self._params.generators_params.grasp_generator.linear_vel, 1e-6)

        # No tool rotation speed limit: the tool joint is locked on TIAGo.
        pose_time = trans_dist / linear_vel
        total_time = max(
            joint_time,
            pose_time,
            self._params.weights.schedule.interpolation_time,
        )
        n_segments = max(1, int(np.ceil(total_time / dt)))

        # No intermediate points needed when transitions are already tiny.
        if n_segments <= 1:
            return []

        alphas = np.linspace(0.0, 1.0, n_segments + 1)[1:-1]
        transition = []
        q_prev = q_start
        for i, alpha in enumerate(alphas):
            q = (1.0 - alpha) * q_start + alpha * q_end
            dq = (q - q_prev) / dt
            T = interpolate_se3(start_pose, end_pose, float(alpha))
            transition.append(self._create_trajectory_point(i, q, dq=dq, ee_pose=T))
            q_prev = q
        return transition

    def _scale_precomputed_trajectory_replay_speed(
        self, trajectory: list[TrajectoryPoint]
    ) -> list[TrajectoryPoint]:
        speed_scale = float(self._params.generators_params.precomputed_replay_speed_scale)
        if len(trajectory) <= 1 or np.isclose(speed_scale, 1.0):
            return trajectory

        dt = self._params.ocp_dt
        original_len = len(trajectory)
        original_duration = (original_len - 1) * dt
        replay_len = max(2, int(np.ceil(original_duration / speed_scale / dt)) + 1)

        q_samples = np.zeros((replay_len, self._nq))
        ee_samples = [pin.SE3.Identity() for _ in range(replay_len)]
        for i in range(replay_len):
            t_original = min(i * dt * speed_scale, original_duration)
            idx_f = t_original / dt
            idx0 = int(np.floor(idx_f))
            idx1 = min(idx0 + 1, original_len - 1)
            alpha = float(idx_f - idx0)
            p0, p1 = trajectory[idx0], trajectory[idx1]
            q_samples[i, :] = (1.0 - alpha) * np.asarray(
                p0.robot_configuration
            ) + alpha * np.asarray(p1.robot_configuration)
            ee_samples[i] = interpolate_se3(
                p0.end_effector_poses[self._tool_frame_id_name],
                p1.end_effector_poses[self._tool_frame_id_name],
                alpha,
            )
        q_samples[-1, :] = np.asarray(trajectory[-1].robot_configuration)
        ee_samples[-1] = copy.copy(trajectory[-1].end_effector_poses[self._tool_frame_id_name])

        dq_samples = np.gradient(q_samples, axis=0) / dt
        dq_samples[-1, :] = np.zeros(self._nv)
        return [
            self._create_trajectory_point(
                i=i, q=q_samples[i, :], dq=dq_samples[i, :], ee_pose=ee_samples[i]
            )
            for i in range(replay_len)
        ]

    def _insert_sequence_to_buffer(
        self,
        generator_name: str,
        q: npt.ArrayLike,
        T_target: pin.SE3,
        T_init: pin.SE3,
        spindle_start: float | None = None,
        spindle_end: float | None = None,
    ) -> int:
        """Gain scheduling (robot held still) followed by the trajectory of the
        generator, as in the Panda demo. `spindle_start` / `spindle_end` are
        spindle speeds commanded when the first / last point of the sequence
        is executed."""
        generator = self._path_generators[generator_name]
        with self._trajectory_buffer_lock:
            wp = self._trajectory_buffer[-1]
        point = wp.point
        w1 = wp.weights
        w2 = generator["weights"]

        dt = self._params.ocp_dt
        gain_schedule_points = int(
            np.ceil(self._params.weights.schedule.interpolation_time / dt)
        )
        # Keep robot stationary while blending gains between stages.
        transition_point = copy.copy(point)
        transition_point.robot_velocity = np.zeros(self._nv)
        transition_point.robot_acceleration = np.zeros(self._nv)

        weighted_trajectory = [
            WeightedTrajectoryPoint(
                point=copy.copy(transition_point),
                weights=interpolate_weights(w1, w2, i / gain_schedule_points),
            )
            for i in range(gain_schedule_points)
        ]

        trajectory = generator["generator"].get_path(q, T_target, T_init=T_init)
        if len(trajectory) > 0:
            # Enforce a proper stop at sequence boundaries to avoid handover bumps.
            trajectory[-1].robot_velocity = np.zeros(self._nv)
            trajectory[-1].robot_acceleration = np.zeros(self._nv)
            transition = self._create_pose_transition_points(
                start_point=point,
                end_point=trajectory[0],
                generator_name=generator_name,
            )
            trajectory = transition + trajectory
        weighted_trajectory += [
            WeightedTrajectoryPoint(point=p, weights=copy.copy(w2)) for p in trajectory
        ]
        if weighted_trajectory and self._params.spindle.enabled:
            if spindle_start is not None:
                weighted_trajectory[0].spindle_speed = spindle_start
            if spindle_end is not None:
                weighted_trajectory[-1].spindle_speed = spindle_end
        with self._trajectory_buffer_lock:
            self._trajectory_buffer.extend(weighted_trajectory)
        return len(weighted_trajectory)

    def _handle_targets(
        self, handle_name: str, q_reference: npt.ArrayLike
    ) -> tuple[pin.SE3, pin.SE3]:
        """Tool poses at grasp and pregrasp of a handle, generic for any hole.

        The handle frame (SRDF, in the object frame) is composed with
        `hpp_handle_to_ee_rot` / `tool_offset_correction`. The pregrasp is
        `clearance` back along the HPP approach axis (handle x). The free
        rotation around the tool axis is aligned with the tool frame at
        `q_reference`.
        """
        handle = self._handles[handle_name]
        return handle_targets(
            self._T_pylone,
            handle["pose"],
            handle["clearance"],
            self._R_insert,
            self._ik.fk(np.asarray(q_reference)).rotation,
        )

    # ── Initialization ───────────────────────────────────────────────────────

    def _initialize_generators(self) -> None:
        from agimus_demo_07_tiago_pro_deburring_ported.planner.hpp.tiago_hpp_planner import (
            TiagoHPPPlanner,
        )
        from agimus_demo_07_tiago_pro_deburring_ported.planner.trajectory_generators.hpp_trajectory import (
            TiagoHPPPathGenerator,
        )

        params = self._params
        gen_params = params.generators_params

        self._ik = ArmIK(
            self._robot_model,
            self._tool_frame_id_name,
            None,
            iterations=gen_params.grasp_generator.ik_iterations,
            tolerance=gen_params.grasp_generator.ik_tolerance,
        )

        trajectory_smoother = None
        interpolation_smoother = BasicInterpolationSmoother(
            robot_model=self._robot_model,
            ocp_dt=params.ocp_dt,
            max_joint_velocity=np.array(params.max_joint_velocity),
        )
        if gen_params.trajectory_smoother == "interpolate":
            trajectory_smoother = interpolation_smoother
        elif gen_params.trajectory_smoother == "ocp":
            # Imported only when used: pulls crocoddyl through agimus_controller.
            from agimus_demo_07_tiago_pro_deburring_ported.planner.ocp.tiago_ocp_smoother import (
                create_ocp_smoother,
            )

            smth = gen_params.ocp_smoother
            trajectory_smoother = create_ocp_smoother(
                robot_model=self._robot_model,
                robot_description=self._robot_description_sc,
                environment_description=self._environment_description_sc,
                interpolation_smoother=interpolation_smoother,
                optimizer_ocp_dt=smth.optimizer_ocp_dt,
                optimizer_ocp_horizon=smth.optimizer_ocp_horizon,
                running_costs=smth.running_costs,
                terminal_costs=smth.terminal_costs,
                robot_collision_links=smth.robot_collision_links,
                environment_links=smth.environment_links,
                collision_distance=smth.collision_distance,
                joint_shrink_range=smth.joint_shrink_range,
                n_threads=smth.n_threads,
                solver_iters=smth.solver_iters,
                qp_iters=smth.qp_iters,
                use_line_search=smth.use_line_search,
                callbacks=smth.callbacks,
                ee_tool_frame=self._tool_frame_id_name,
                w_robot_velocity=smth.w_robot_velocity,
                w_robot_effort=smth.w_robot_effort,
                running_w_robot_configuration=smth.running_w_robot_configuration,
                running_w_frame_rotation=smth.running_w_frame_rotation,
                running_w_frame_translation=smth.running_w_frame_translation,
                terminal_w_robot_configuration=smth.terminal_w_robot_configuration,
                terminal_w_frame_rotation=smth.terminal_w_frame_rotation,
                terminal_w_frame_translation=smth.terminal_w_frame_translation,
                moving_joints=self._moving_joints,
            )

        hpp_params = gen_params.hpp_generator
        locked = dict(zip(params.locked_joints.names, params.locked_joints.values))
        locked.pop("", None)
        planner = TiagoHPPPlanner(
            robot_description=self._robot_description,
            robot_srdf_path=hpp_params.robot_srdf_path,
            object_urdf_path=hpp_params.deburred_object_urdf_path,
            object_srdf_path=params.handles_srdf_path,
            ground_urdf_path=hpp_params.ground_urdf_path,
            ground_srdf_path=hpp_params.ground_srdf_path,
            robot_name=hpp_params.robot_name,
            gripper_name=hpp_params.gripper_name,
            object_name=hpp_params.deburred_object_name,
            handles=list(hpp_params.handles),
            handle_to_tool=pin.SE3(self._R_insert.rotation, np.zeros(3)),
            moving_joints=self._moving_joints,
            locked_joints=locked,
            security_margin=hpp_params.security_margin,
            approach_tool_margin=hpp_params.approach_tool_margin,
            max_attempts=hpp_params.max_attempts,
            max_iterations=hpp_params.max_iterations,
            shortcut_passes=hpp_params.shortcut_passes,
            logger=self.get_logger(),
        )
        self._registered_handles = set(planner.handles)
        self.get_logger().info(f"HPP graph built with handles: {sorted(self._registered_handles)}")
        if params.visualization.use_viser:
            try:
                planner.init_viewer()
            except Exception as e:
                self.get_logger().warn(f"Failed to start Viser: {e}")

        self._hpp_generator = TiagoHPPPathGenerator(
            planner=planner,
            robot_model=self._robot_model,
            ocp_dt=params.ocp_dt,
            tool_frame_id=self._tool_frame_id_name,
            measurement_frame_id=params.measurement_frame_id,
            slowdown_factor=hpp_params.slowdown_factor,
            trajectory_smoother=trajectory_smoother,
        )
        self._path_generators[STAGE_FREE]["generator"] = self._hpp_generator

        grasp = gen_params.grasp_generator
        self._path_generators[STAGE_INSERT]["generator"] = TiagoGraspPathGenerator(
            robot_model=self._robot_model,
            ik=self._ik,
            ocp_dt=params.ocp_dt,
            linear_vel=grasp.linear_vel,
            linear_acc=grasp.linear_acc,
            linear_jerk=grasp.linear_jerk,
            tool_frame_id=self._tool_frame_id_name,
            measurement_frame_id=params.measurement_frame_id,
        )
        self._update_metal_generator()

    def _update_metal_generator(self) -> None:
        metal = self._params.generators_params.metal_deburring_generator
        self._path_generators[STAGE_CONTACT]["generator"] = TiagoMetalDeburringPathGenerator(
            robot_model=self._robot_model,
            ocp_dt=self._params.ocp_dt,
            positioning_time=metal.positioning_time,
            positioning_force=metal.positioning_force,
            deburring_time=metal.deburring_time,
            deburring_force=metal.deburring_force,
            force_rate_up=metal.force_rate_up,
            force_rate_down=metal.force_rate_down,
            tool_frame_id=self._tool_frame_id_name,
            measurement_frame_id=self._params.measurement_frame_id,
        )

    def _initialization_watchdog_cb(self) -> None:
        self._update_params()

        for topic_name, obj in (
            (self._robot_description_sub.topic, self._robot_model),
            (self._environment_description_sub.topic, self._environment_description),
            (self._robot_description_sc_sub.topic, self._robot_description_sc),
            (self._environment_description_sc_sub.topic, self._environment_description_sc),
            (self._joint_states_sub.topic, self._joint_states),
            (self._buffer_size_sub.topic, self._buffer_size),
        ):
            if obj is None:
                self.get_logger().info(
                    f"Waiting for topic '{topic_name}'...", throttle_duration_sec=5.0
                )
                return

        if not self._path_generators_initialized:
            try:
                self._initialize_generators()
                self.get_logger().info("Trajectory generators initialized!")
                self._path_generators_initialized = True
            except Exception as e:
                self.get_logger().error(f"Failed to initialize generators! Reason: {str(e)}")
                raise e

        try:
            T_msg = self._tf_buffer.lookup_transform(
                self._params.world_frame_id,
                self._params.deburred_object_frame_id,
                rclpy.time.Time(),
            ).transform
            self._T_pylone = pin.SE3(
                pin.Quaternion(np.array([getattr(T_msg.rotation, v) for v in "xyzw"])),
                np.array([getattr(T_msg.translation, v) for v in "xyz"]),
            )
            self._hpp_generator.update_deburred_object_pose(self._T_pylone)
        except TransformException:
            self.get_logger().info(
                "Waiting for transformation between "
                f"'{self._params.world_frame_id}' and "
                f"'{self._params.deburred_object_frame_id}'...",
                throttle_duration_sec=5.0,
            )
            return

        self._node_initialized = True
        self.get_logger().info("Node initialized.", once=True)

        with self._trajectory_buffer_lock:
            if len(self._trajectory_buffer) <= 1 and not self._waiting_for_planner:
                self.get_logger().info(
                    "Waiting for goal to be set via action...", throttle_duration_sec=5.0
                )

    # ── Action / services ────────────────────────────────────────────────────

    def _goal_callback(self, goal_request) -> GoalResponse:
        if not self._node_initialized:
            self.get_logger().error("Unable to start planning. The node is not initialized yet!")
            return GoalResponse.REJECT
        if self._waiting_for_planner:
            self.get_logger().error("Unable to start planning. Waiting for the planner!")
            return GoalResponse.REJECT
        with self._trajectory_buffer_lock:
            if len(self._trajectory_buffer) > 1:
                self.get_logger().error("Unable to accept new goals. Still executing previous one!")
                return GoalResponse.REJECT
        name = goal_request.handle_name
        if name != TUCK_HANDLE and name not in self._registered_handles:
            self.get_logger().error(
                f"Invalid handle name '{name}'. Registered handles: "
                f"{sorted(self._registered_handles)} (or '{TUCK_HANDLE}')."
            )
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _hold_last_published_point(self) -> None:
        """Replace the buffer by a stationary copy of the last point sent to the
        MPC, so that it holds the robot instead of starving. Expects the
        buffer lock to be held."""
        self._trajectory_buffer.clear()
        if self._last_published is not None:
            hold = copy.deepcopy(self._last_published)
            hold.point.robot_velocity = np.zeros(self._nv)
            hold.point.robot_acceleration = np.zeros(self._nv)
            self._trajectory_buffer.append(hold)

    def _cancel_callback(self, _) -> CancelResponse:
        self.get_logger().info("Trajectory execution was canceled.")
        with self._trajectory_buffer_lock:
            self._hold_last_published_point()
        self._stop_spindle()
        return CancelResponse.ACCEPT

    def _set_execution_paused_cb(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        self._execution_paused = request.data
        state = "paused" if self._execution_paused else "resumed"
        self.get_logger().info(f"Trajectory execution {state}.")
        response.success = True
        response.message = state
        return response

    # ── Spindle ──────────────────────────────────────────────────────────────

    def _publish_spindle(self, speed: float) -> None:
        self._spindle_pub.publish(Float64MultiArray(data=[float(speed)]))
        self.get_logger().info(f"Spindle speed -> {float(speed):g}")

    def _schedule_spindle(self, speed: float, delay: float) -> None:
        timer = threading.Timer(max(delay, 0.0), self._publish_spindle, args=(speed,))
        timer.daemon = True
        self._spindle_timers = [t for t in self._spindle_timers if t.is_alive()]
        self._spindle_timers.append(timer)
        timer.start()

    def _stop_spindle(self) -> None:
        for t in self._spindle_timers:
            t.cancel()
        self._spindle_timers = []
        if self._params.spindle.enabled:
            self._publish_spindle(0.0)

    # ── Planning ─────────────────────────────────────────────────────────────

    def _plan_free_motion(self, handle_name: str, robot_configuration) -> list:
        """Approach to the pregrasp of a handle or motion to tuck, possibly
        loaded from / saved to precomputed trajectories."""
        trajectory_filename = None
        compute_new_trajectory = True
        if self._use_precomputed_trajectories:
            trajectory_filename = (
                self._trajectories_folder / f"{self._last_handle}_to_{handle_name}.pickle"
            )
            compute_new_trajectory = (
                self._last_handle == "none" or not trajectory_filename.is_file()
            )

        if compute_new_trajectory:
            if handle_name == TUCK_HANDLE:
                trajectory = self._hpp_generator.get_path_to_configuration(
                    robot_configuration, np.array(self._params.tuck.right_arm), TUCK_HANDLE
                )
            else:
                trajectory = self._hpp_generator.get_path(
                    robot_configuration, None, handle_name
                )
            if self._use_precomputed_trajectories and self._last_handle != "none":
                self.get_logger().info(f"Saving new trajectory: {trajectory_filename}")
                with open(trajectory_filename, "wb") as f:
                    pickle.dump(trajectory, f, protocol=pickle.HIGHEST_PROTOCOL)
        else:
            self.get_logger().info(f"Loading trajectory from a file: {trajectory_filename}")
            with open(trajectory_filename, "rb") as f:
                trajectory = pickle.load(f)
            # Configurations found by HPP are unknown for loaded trajectories.
            self._hpp_generator.last_pregrasp_configuration = None
            self._hpp_generator.last_grasp_configuration = None

        if self._use_precomputed_trajectories:
            old_len = len(trajectory)
            trajectory = self._scale_precomputed_trajectory_replay_speed(trajectory)
            if len(trajectory) != old_len:
                self.get_logger().info(
                    "Applied precomputed replay speed scaling "
                    f"(x{self._params.generators_params.precomputed_replay_speed_scale:.3f}): "
                    f"{old_len} -> {len(trajectory)} points."
                )
        if len(trajectory) > 0:
            trajectory[-1].robot_velocity = np.zeros(self._nv)
            trajectory[-1].robot_acceleration = np.zeros(self._nv)
        return trajectory

    def _publish_path_markers(self) -> None:
        now = self.get_clock().now().to_msg()
        with self._trajectory_buffer_lock:
            lifetime = len(self._trajectory_buffer) * self._params.ocp_dt * 1.25

        def _create_marker(marker_id: int, point: TrajectoryPoint) -> Marker:
            pose = pin.SE3ToXYZQUAT(point.end_effector_poses[self._tool_frame_id_name])
            marker = copy.deepcopy(self._marker_base)
            marker.id = marker_id
            marker.header.stamp = now
            marker.pose = Pose(
                position=Point(**dict(zip("xyz", pose[:3]))),
                orientation=Quaternion(**dict(zip("xyzw", pose[3:]))),
            )
            marker.lifetime = Duration(seconds=lifetime).to_msg()
            return marker

        with self._trajectory_buffer_lock:
            self._path_publisher.publish(
                MarkerArray(
                    markers=[
                        _create_marker(i, wp.point)
                        # Points are dense, they can be significantly downsampled
                        for i, wp in enumerate(self._trajectory_buffer)
                        if i % 60 == 0
                    ]
                )
            )

    def _planner_cb(self, goal_handle) -> DeburringPlanner.Result:
        self._update_params()

        handle_name = goal_handle.request.handle_name
        is_tuck = handle_name == TUCK_HANDLE
        self.get_logger().info(f"Received new goal handle point: {handle_name}")

        feedback_msg = DeburringPlanner.Feedback()
        feedback_msg.progress = 0.0
        feedback_msg.planing = True
        goal_handle.publish_feedback(feedback_msg)

        initial_trajectory_len = 0
        self._waiting_for_planner = True
        try:
            # Pick up runtime changes of the force profile parameters.
            self._update_metal_generator()
            with self._trajectory_buffer_lock:
                if len(self._trajectory_buffer) >= 1:
                    wp = copy.deepcopy(self._trajectory_buffer[0])
                    self._trajectory_buffer.clear()
                    self._trajectory_buffer.append(wp)
                else:
                    self._trajectory_buffer.clear()

            q_pregrasp = None
            q_grasp = None
            if goal_handle.request.do_plan or is_tuck:
                robot_configuration = self._get_remapped_joints()
                trajectory = self._plan_free_motion(handle_name, robot_configuration)
                q_pregrasp = self._hpp_generator.last_pregrasp_configuration
                q_grasp = self._hpp_generator.last_grasp_configuration

                # Interpolate between where the robot is and where the
                # trajectory starts to avoid abrupt motion (Panda demo).
                robot_configuration = self._get_remapped_joints()
                q0 = trajectory[0].robot_configuration
                dt = self._params.ocp_dt
                velocity_scale = np.abs(q0 - robot_configuration) / np.asarray(
                    self._params.max_joint_velocity
                )
                n_interp = np.ceil(velocity_scale / dt)
                n_interp = int(np.max(np.append(n_interp, 2)) * 2.5)
                interpolated = np.linspace(robot_configuration, q0, n_interp)
                trajectory = [
                    self._create_trajectory_point(i, interpolated[i, :])
                    for i in range(n_interp)
                ] + trajectory

                weights = self._path_generators[STAGE_FREE]["weights"]
                weighted_trajectory = [
                    WeightedTrajectoryPoint(point=p, weights=copy.copy(weights))
                    for p in trajectory
                ]
                with self._trajectory_buffer_lock:
                    if (
                        len(self._trajectory_buffer) == 1
                        and self._trajectory_buffer[0].weights != weights
                    ):
                        # Blend from the weights currently held by the MPC.
                        w1 = self._trajectory_buffer[0].weights
                        n = int(np.ceil(self._params.weights.schedule.interpolation_time / dt))
                        hold = copy.copy(trajectory[0])
                        weighted_trajectory = [
                            WeightedTrajectoryPoint(
                                point=copy.copy(hold),
                                weights=interpolate_weights(w1, weights, i / n),
                            )
                            for i in range(n)
                        ] + weighted_trajectory
                    self._trajectory_buffer.extend(weighted_trajectory)
                    initial_trajectory_len += len(weighted_trajectory)

            if goal_handle.request.do_insertion and not is_tuck:
                if goal_handle.request.do_plan:
                    with self._trajectory_buffer_lock:
                        q = np.asarray(self._trajectory_buffer[-1].point.robot_configuration)
                else:
                    q = self._get_remapped_joints()
                    with self._trajectory_buffer_lock:
                        if len(self._trajectory_buffer) == 0:
                            self._trajectory_buffer.append(
                                WeightedTrajectoryPoint(
                                    point=self._create_trajectory_point(0, q),
                                    weights=copy.copy(
                                        self._path_generators[STAGE_FREE]["weights"]
                                    ),
                                )
                            )
                T_handle_rot, T_pregrasp_rot = self._handle_targets(handle_name, q)

                if q_grasp is not None:
                    mismatch = np.linalg.norm(
                        self._ik.fk(q_grasp).translation - T_handle_rot.translation
                    )
                    if mismatch > MAX_GRASP_MISMATCH:
                        raise RuntimeError(
                            f"Grasp found by HPP is {mismatch * 1e3:.1f} mm away from the "
                            "handle pose computed from the SRDF. Check "
                            "`hpp_handle_to_ee_rot` and the pylone TF."
                        )

                insert_generator = self._path_generators[STAGE_INSERT]["generator"]
                # Insert into the hole
                insert_generator.set_end_configuration(q_grasp)
                initial_trajectory_len += self._insert_sequence_to_buffer(
                    STAGE_INSERT, q, T_handle_rot, T_pregrasp_rot
                )
                self.get_logger().info(
                    f"Insertion line error: {insert_generator.max_line_error * 1e3:.2f} mm"
                )
                # Perform deburring, spindle on during the stage (the weight
                # blend doubles as spin-up time), off once the force is unloaded.
                with self._trajectory_buffer_lock:
                    q_contact = self._trajectory_buffer[-1].point.robot_configuration
                initial_trajectory_len += self._insert_sequence_to_buffer(
                    STAGE_CONTACT,
                    q_contact,
                    T_handle_rot,
                    T_pregrasp_rot,
                    spindle_start=self._params.spindle.speed,
                    spindle_end=0.0,
                )
                # Retract from the hole
                insert_generator.set_end_configuration(q_pregrasp if q_pregrasp is not None else q)
                with self._trajectory_buffer_lock:
                    q_contact = self._trajectory_buffer[-1].point.robot_configuration
                initial_trajectory_len += self._insert_sequence_to_buffer(
                    STAGE_INSERT, q_contact, T_pregrasp_rot, T_handle_rot
                )

            feedback_msg.planing = False
            goal_handle.publish_feedback(feedback_msg)

            if self._params.visualization.publish_path:
                self._publish_path_markers()
        except Exception as e:
            self._waiting_for_planner = False
            with self._trajectory_buffer_lock:
                self._hold_last_published_point()
            error_msg = f"Failed to plan a trajectory to a handle '{handle_name}'. Reason: {str(e)}"
            self.get_logger().error(error_msg)
            result = DeburringPlanner.Result()
            result.error_msg = error_msg
            goal_handle.abort()
            return result

        self._waiting_for_planner = False
        with self._trajectory_buffer_lock:
            buffer_len = len(self._trajectory_buffer)
        while rclpy.ok() and buffer_len > 1:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return DeburringPlanner.Result()
            feedback_msg.progress = 1.0 - (buffer_len / max(initial_trajectory_len, 1))
            goal_handle.publish_feedback(feedback_msg)
            time.sleep(0.1)
            with self._trajectory_buffer_lock:
                buffer_len = len(self._trajectory_buffer)

        self._last_handle = handle_name
        goal_handle.succeed()
        return DeburringPlanner.Result()

    # ── Streaming to the MPC ─────────────────────────────────────────────────

    def _to_mpc_msg(self, wp: WeightedTrajectoryPoint) -> MpcInput:
        msg = weighted_traj_point_to_mpc_msg(wp)
        msg.id = self._next_mpc_input_id
        self._next_mpc_input_id += 1
        # agimus_controller takes ee_inputs[0] as the end effector frame.
        msg.ee_inputs = sorted(
            msg.ee_inputs, key=lambda e: e.frame_id != self._tool_frame_id_name
        )
        return msg

    def _publish_mpc_input_cb(self) -> None:
        if self._execution_paused or self._buffer_size is None:
            return
        with self._trajectory_buffer_lock:
            self._buffer_len = len(self._trajectory_buffer)
        if not self._buffer_len:
            return
        if self._buffer_size >= self._params.ocp_buffer_size:
            return

        n_points = self._params.ocp_buffer_size - self._buffer_size
        messages = []
        with self._trajectory_buffer_lock:
            for k in range(n_points):
                if len(self._trajectory_buffer) == 1:
                    wp = self._trajectory_buffer[0]
                    # Hold the last point: fire its event only once.
                    speed = wp.__dict__.pop("spindle_speed", None)
                else:
                    wp = self._trajectory_buffer.popleft()
                    speed = getattr(wp, "spindle_speed", None)
                if speed is not None:
                    # Command the spindle when the point is executed by the MPC.
                    delay = (self._buffer_size + k) * self._params.ocp_dt
                    self._schedule_spindle(speed, delay)
                messages.append(self._to_mpc_msg(wp))
                self._last_published = wp
        # Count the published points until the controller reports its size again.
        self._buffer_size += len(messages)

        if self._mpc_target_pose is not None and messages:
            self._mpc_target_pose.publish(
                PoseStamped(
                    header=Header(
                        stamp=self.get_clock().now().to_msg(),
                        frame_id=self._params.world_frame_id,
                    ),
                    pose=messages[-1].ee_inputs[0].pose,
                )
            )
        for msg in messages:
            self._mpc_input_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = DeburringPathPlanner()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
        node.destroy_node()
    except (KeyboardInterrupt, ParameterException, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
