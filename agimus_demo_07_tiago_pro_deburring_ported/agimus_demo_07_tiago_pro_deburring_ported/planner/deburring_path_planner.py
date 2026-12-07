import copy
import pickle
import threading
import time
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass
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
from rcl_interfaces.msg import SetParametersResult  # noqa: E402
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3  # noqa: E402
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.exceptions import ParameterException  # noqa: E402
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import ColorRGBA, Header, Int32, String  # noqa: E402  # Float64MultiArray: spindle, commented out
from std_srvs.srv import SetBool  # noqa: E402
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
    limit_depth,
    interpolate_se3,
)

TUCK_HANDLE = "tuck"
STAGE_FREE = "follow_joint_trajectory"
STAGE_INSERT = "insert_retract_tool"
STAGE_CONTACT = "deburring_motion"
STAGES = (STAGE_FREE, STAGE_INSERT, STAGE_CONTACT)
# Weights with one element per moving joint.
JOINT_WEIGHTS = (
    "w_robot_configuration",
    "w_robot_velocity",
    "w_robot_acceleration",
    "w_robot_effort",
)
# Maximum distance [m] between the grasp found by HPP and the handle pose
# computed from the SRDF.
MAX_GRASP_MISMATCH = 0.005
# Max joint distance [rad] between the robot and the start of the saved
# trajectory from the initial configuration (`none_to_<handle>.pickle`) for it
# to be reused.
MAX_INITIAL_CONFIGURATION_ERROR = 0.2
# Hardcoded pose of the pylone (`pylone_link`) in the robot `base_footprint`
# frame, [x, y, z, qx, qy, qz, qw]. Same values as config/pylone_pose.yaml,
# formerly published as a static TF by the bringup and looked up here. Must be
# kept in sync with config/pylone_pose.yaml (environment description, Gazebo).
PYLONE_POSE_XYZQUAT = (1.0829, -0.3073, 0.7396, 0.007251, 0.001661, -0.758931, 0.651128)


def _pylone_pose() -> pin.SE3:
    xyzquat = np.array(PYLONE_POSE_XYZQUAT)
    # XYZQUATToSE3 does not normalize the quaternion.
    xyzquat[3:] /= np.linalg.norm(xyzquat[3:])
    return pin.XYZQUATToSE3(xyzquat)


@dataclass(eq=False)
class DeburringTrajectoryPoint(WeightedTrajectoryPoint):
    """Weighted trajectory point, optionally switching the spindle speed when
    the MPC reaches it.

    `stage` names the `weights.<stage>` group of the point. Tagged points take
    the current weights of their stage when they are published, so weights
    changed at runtime also apply to points already in the buffer. Gain
    scheduling points blend from the weights of stage `blend_from` (from
    `weights` if None) to those of `stage` with `blend_alpha`. Untagged points
    keep `weights`.

    `force_weight_scale` multiplies the force weights of the point, if not
    None. It ramps the force weight of the deburring stage while the force
    reference is zero.

    `position_weight_scale` multiplies the end effector translation weights of
    the point, if not None. It hands the tool over from position tracking to
    force tracking during the deburring stage, see
    TiagoMetalDeburringPathGenerator.compute_profile.
    """

    # spindle_speed: float | None = None
    stage: str | None = None
    blend_from: str | None = None
    blend_alpha: float | None = None
    force_weight_scale: float | None = None
    position_weight_scale: float | None = None
    # First point of the release where the tool position weight comes back:
    # publishing it latches the release anchor, see
    # DeburringPathPlanner._latch_release_anchor.
    latch_release_pose: bool = False
    # Fraction of `release_backoff_distance` the tool position reference is
    # moved back from the release anchor along the tool axis, None to keep the
    # planned reference (limited to the fully backed off depth once latched).
    release_backoff: float | None = None


def _scale_force_weights(
    weights: TrajectoryPointWeights,
    scale: float | None,
    position_scale: float | None = None,
) -> TrajectoryPointWeights:
    """Returns a copy of `weights` with the force weights multiplied by `scale`
    and the end effector translation weights (first 3 elements of
    `w_end_effector_poses`, the rotation weights are kept) multiplied by
    `position_scale`. A None scale leaves the corresponding weights as is."""
    scale_forces = scale is not None and bool(weights.w_forces)
    scale_position = position_scale is not None and bool(weights.w_end_effector_poses)
    if not (scale_forces or scale_position):
        return weights
    weights = copy.copy(weights)
    if scale_forces:
        weights.w_forces = {
            k: np.asarray(w) * scale for k, w in weights.w_forces.items()
        }
    if scale_position:
        poses = {}
        for k, w in weights.w_end_effector_poses.items():
            w = np.array(w, dtype=float)
            w[:3] *= position_scale
            poses[k] = w
        weights.w_end_effector_poses = poses
    return weights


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
        # Environment of the OCP smoother, generated with xacro on first use,
        # see _ocp_environment_description().
        self._ocp_environment_description_cache: str | None = None
        self._tool_frame_id_name: str = self._params.tool_frame_id
        self._tool_frame_id_pin_frame: int | None = None
        self._joint_states: DynamicJointState | None = None
        self._marker_base: Marker | None = None
        # The MPC buffer is assumed empty until /mpc_buffer_size says otherwise:
        # agimus_controller only publishes it once it runs, which needs the
        # points streamed when execution starts.
        self._buffer_size: int = 0
        self._path_generators_initialized = False
        self._moving_joints = list(self._params.moving_joints)
        self._nv = len(self._moving_joints)
        self._nq = len(self._moving_joints)
        # Registered after the ParamListener callback, so it runs first and
        # rejects wrong sizes before the listener stores them.
        self.add_on_set_parameters_callback(self._validate_params_cb)
        self._params_lock = threading.Lock()
        # (weights before the last change, MPC input id at which the blend to
        # the new weights starts, new weights), see _stage_weights_at.
        self._weights_state: tuple[dict | None, int, dict] | None = None
        self._T_pylone: pin.SE3 = _pylone_pose()
        self._last_handle = "none"
        self._ik: ArmIK | None = None
        self._hpp_generator = None
        self._registered_handles: set[str] = set()

        # Conversion between HPP handles and the tool frame. The offset
        # correction is expressed in the rotated handle frame. HPP gets the
        # same transform so that both target the same cutter pose.
        R_insert = pin.rpy.rpyToMatrix(np.array(self._params.hpp_handle_to_ee_rot))
        self._R_insert = pin.SE3(
            R_insert, R_insert @ np.array(self._params.tool_offset_correction)
        )

        self._path_generators = {
            name: {"generator": None, "weights": None} for name in STAGES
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

        tree = ET.parse(self._params.handles_srdf_path)
        self._handles = {}
        for handle in tree.getroot().findall("handle"):
            pos = handle.find("position")
            # Quaternions in the SRDF are rounded and XYZQUATToSE3 does not
            # normalize them.
            quat = np.fromstring(pos.get("xyzw"), count=4, sep=" ")
            pose = pin.XYZQUATToSE3(
                np.concatenate(
                    (
                        np.fromstring(pos.get("xyz"), count=3, sep=" "),
                        quat / np.linalg.norm(quat),
                    ),
                )
            )
            self._handles[handle.get("name")] = {
                "pose": pose,
                "clearance": float(handle.get("clearance")),
            }

        self._node_initialized = False
        self._waiting_for_planner = False
        self._execution_paused = False
        self._cancel_requested = threading.Event()
        self._trajectory_buffer_lock = threading.Lock()
        self._trajectory_buffer: deque[DeburringTrajectoryPoint] = deque()

        # Streaming state, see _publish_mpc_input_cb.
        self._next_mpc_input_id = 0
        self._last_published: DeburringTrajectoryPoint | None = None
        # (anchor position, insertion axis, backoff distance) in world, set when
        # releasing the force, see _latch_release_anchor and
        # _apply_release_anchor. Reset by every new goal and on cancel.
        self._release_anchor: tuple[np.ndarray, np.ndarray, float] | None = None
        # self._spindle_timers: list[threading.Timer] = []

        self._update_params(first_call=True)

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
        self._joint_states_sub = self.create_subscription(
            DynamicJointState,
            "/joint_torque_state_broadcaster/dynamic_joint_states",
            self._joint_state_cb,
            10,
        )
        self._buffer_size_sub = self.create_subscription(
            Int32,
            "/mpc_buffer_size",
            self._buffer_size_cb,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

        # Publishers
        self._mpc_input_pub = self.create_publisher(
            MpcInput,
            "/mpc_input",
            qos_profile=QoSProfile(
                depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT
            ),
        )
        # self._spindle_pub = self.create_publisher(
        # Float64MultiArray, f"/{self._params.spindle.controller}/commands", 10
        # )

        if self._params.visualization.publish_path:
            self._path_publisher = self.create_publisher(MarkerArray, "hpp_path", 10)
            self._mpc_target_pose = self.create_publisher(
                PoseStamped, "target_pose", 10
            )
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

    def _validate_params_cb(self, parameters: list[Parameter]) -> SetParametersResult:
        """Rejects arrays whose size differs from the number of moving joints,
        e.g. when set at runtime from the rqt weights plugin."""
        sized = {"tuck.right_arm"} | {
            f"weights.{stage}.{name}" for stage in STAGES for name in JOINT_WEIGHTS
        }
        for param in parameters:
            if param.name in sized and len(param.value) != self._nq:
                return SetParametersResult(
                    successful=False,
                    reason=f"'{param.name}' has {len(param.value)} elements "
                    f"while {self._nq} expected.",
                )
        return SetParametersResult(successful=True)

    def _update_params(self, first_call: bool = False) -> None:
        with self._params_lock:
            if not (first_call or self._param_listener.is_old(self._params)):
                return
            if not first_call:
                self._param_listener.refresh_dynamic_parameters()
                self._params = self._param_listener.get_params()
            self._update_params_locked()

    def _update_params_locked(self) -> None:
        if len(self._params.tuck.right_arm) != self._nq:
            e = ParameterException(
                f"Param 'tuck.right_arm' has {len(self._params.tuck.right_arm)} "
                f"elements while {self._nq} expected!",
                ("tuck.right_arm",),
            )
            self.get_logger().error(str(e))
            raise e

        new_weights = {}
        for weights_group in STAGES:
            stage_weights = getattr(self._params.weights, weights_group)
            for param_name in JOINT_WEIGHTS:
                param_len = len(getattr(stage_weights, param_name))
                if param_len != self._nq:
                    e = ParameterException(
                        f"Param 'weights.{weights_group}.{param_name}' has {param_len} "
                        f"elements while {self._nq} expected!",
                        (f"weights.{weights_group}.{param_name}",),
                    )
                    self.get_logger().error(str(e))
                    raise e
            new_weights[weights_group] = TrajectoryPointWeights(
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
                w_nullspace_pos=0.0,
            )

        if self._weights_state is None:
            self._weights_state = (None, 0, new_weights)
        elif any(new_weights[s] != self._weights_state[2][s] for s in STAGES):
            # Blend from the weights in effect at the next published point,
            # also when the previous blend is not finished.
            start_id = self._next_mpc_input_id
            previous = self._stage_weights_at(start_id)
            changed = [s for s in STAGES if new_weights[s] != self._weights_state[2][s]]
            self._weights_state = (previous, start_id, new_weights)
            self.get_logger().info(
                f"Weights of {changed} changed, blending over "
                f"{self._params.weights.schedule.interpolation_time:.2f} s from "
                "the next point sent to the MPC."
            )
        for weights_group in STAGES:
            self._path_generators[weights_group]["weights"] = new_weights[weights_group]

        scale = self._params.visualization.marker_size
        self._marker_base = Marker(
            header=Header(frame_id=self._params.world_frame_id),
            ns="hpp_path",
            type=Marker.SPHERE,
            action=Marker.ADD,
            scale=Vector3(x=scale, y=scale, z=scale),
            color=ColorRGBA(
                **dict(zip("rgba", self._params.visualization.marker_color))
            ),
            lifetime=Duration(seconds=self._params.rate * 1.25).to_msg(),
        )

    def _stage_weights_at(self, mpc_input_id: int) -> dict[str, TrajectoryPointWeights]:
        """Returns the weights of each stage for the MPC input `mpc_input_id`.
        After a runtime change they blend linearly to the new values over
        `weights.schedule.interpolation_time`."""
        previous, start_id, new = self._weights_state
        if previous is None:
            return new
        n = self._params.weights.schedule.interpolation_time / self._params.ocp_dt
        alpha = 1.0 if n <= 0.0 else (mpc_input_id - start_id + 1) / n
        if alpha >= 1.0:
            return new
        return {s: interpolate_weights(previous[s], new[s], alpha) for s in STAGES}

    @staticmethod
    def _point_weights(
        wp: DeburringTrajectoryPoint, stage_weights: dict[str, TrajectoryPointWeights]
    ) -> TrajectoryPointWeights:
        """Returns the weights of `wp` given the weights of each stage."""
        if wp.blend_alpha is None:
            weights = stage_weights[wp.stage]
        elif wp.blend_from is None:
            # Blend from weights of an untagged point, kept as planned.
            return wp.weights
        else:
            weights = interpolate_weights(
                stage_weights[wp.blend_from], stage_weights[wp.stage], wp.blend_alpha
            )
        return _scale_force_weights(
            weights, wp.force_weight_scale, wp.position_weight_scale
        )

    def _locked_joints(self) -> dict[str, float]:
        locked = dict(
            zip(self._params.locked_joints.names, self._params.locked_joints.values)
        )
        # The parameter defaults to [''] as ROS parameters cannot be empty arrays.
        locked.pop("", None)
        return locked

    def _robot_description_cb(self, msg: String) -> None:
        if self._robot_model is not None:
            return
        self._robot_description = msg.data
        # The URDF is the whole robot, keep only the joints controlled by the MPC.
        self._robot_model = build_reduced_model(
            self._robot_description, self._moving_joints, self._locked_joints()
        )
        self._robot_data = self._robot_model.createData()
        self._tool_frame_id_pin_frame = self._robot_model.getFrameId(
            self._tool_frame_id_name
        )

    def _robot_description_sc_cb(self, msg: String) -> None:
        self._robot_description_sc = msg.data

    def _environment_description_cb(self, msg: String) -> None:
        self._environment_description = msg.data

    def _ocp_environment_description(self) -> str:
        """Environment of the OCP smoother (and its collision viewer),
        generated from environment.urdf.xacro with the simplified collision
        links and the hardcoded pylone pose, instead of being taken from
        /environment_description_with_collision."""
        if self._ocp_environment_description_cache is None:
            from agimus_demo_07_tiago_pro_deburring_ported.planner.ocp.environment import (
                environment_xacro_path,
                generate_ocp_environment_description,
            )

            self._ocp_environment_description_cache = (
                generate_ocp_environment_description(self._T_pylone)
            )
            self.get_logger().info(
                "OCP smoother environment generated from "
                f"'{environment_xacro_path()}' (with_sc:=true)."
            )
        return self._ocp_environment_description_cache

    def _joint_state_cb(self, msg: DynamicJointState) -> None:
        self._joint_states = msg

    def _buffer_size_cb(self, msg: Int32) -> None:
        self._buffer_size = msg.data

    def _joint_interfaces(self, joint_name: str) -> dict[str, float] | None:
        msg = self._joint_states
        if msg is None or joint_name not in msg.joint_names:
            return None
        values = msg.interface_values[msg.joint_names.index(joint_name)]
        return dict(zip(values.interface_names, values.values))

    def _get_remapped_joints(self) -> npt.ArrayLike:
        q = np.zeros(self._nq)
        for i, name in enumerate(self._moving_joints):
            interfaces = self._joint_interfaces(name)
            if interfaces is None:
                raise RuntimeError(f"Joint '{name}' missing in joint states.")
            # Prefer the output shaft encoder when the joint has one.
            value = interfaces.get("absolute_position", interfaces.get("position"))
            if value is None or not np.isfinite(value):
                raise RuntimeError(
                    f"No finite position for joint '{name}' in joint states "
                    f"(interfaces: {list(interfaces)})."
                )
            q[i] = value
        return q

    def _get_joint_velocities(self) -> npt.ArrayLike | None:
        v = np.zeros(self._nv)
        for i, name in enumerate(self._moving_joints):
            interfaces = self._joint_interfaces(name)
            if interfaces is None or "velocity" not in interfaces:
                return None
            v[i] = interfaces["velocity"]
        return v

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

        joint_time = float(
            np.max(
                np.abs(q_end - q_start) / np.asarray(self._params.max_joint_velocity)
            )
        )
        pose_time = 0.0
        if generator_name == STAGE_INSERT:
            linear_vel = max(
                self._params.generators_params.grasp_generator.linear_vel, 1e-6
            )
            delta_pose = start_pose.inverse() * end_pose
            pose_time = np.linalg.norm(delta_pose.translation) / linear_vel
        total_time = max(
            joint_time, pose_time, self._params.weights.schedule.interpolation_time
        )
        n_segments = max(1, int(np.ceil(total_time / dt)))
        if n_segments <= 1:
            return []

        transition = []
        q_prev = q_start
        for i, alpha in enumerate(np.linspace(0.0, 1.0, n_segments + 1)[1:-1]):
            q = (1.0 - alpha) * q_start + alpha * q_end
            T = interpolate_se3(start_pose, end_pose, float(alpha))
            transition.append(
                self._create_trajectory_point(i, q, dq=(q - q_prev) / dt, ee_pose=T)
            )
            q_prev = q
        return transition

    def _scale_precomputed_trajectory_replay_speed(
        self, trajectory: list[TrajectoryPoint]
    ) -> list[TrajectoryPoint]:
        speed_scale = float(
            self._params.generators_params.precomputed_replay_speed_scale
        )
        if len(trajectory) <= 1 or np.isclose(speed_scale, 1.0):
            return trajectory

        dt = self._params.ocp_dt
        original_len = len(trajectory)
        original_duration = (original_len - 1) * dt
        replay_len = max(2, int(np.ceil(original_duration / speed_scale / dt)) + 1)

        q_samples = np.zeros((replay_len, self._nq))
        ee_samples = [pin.SE3.Identity() for _ in range(replay_len)]
        for i in range(replay_len):
            idx_f = min(i * dt * speed_scale, original_duration) / dt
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
        ee_samples[-1] = copy.copy(
            trajectory[-1].end_effector_poses[self._tool_frame_id_name]
        )

        dq_samples = np.gradient(q_samples, axis=0) / dt
        dq_samples[-1, :] = np.zeros(self._nv)
        return [
            self._create_trajectory_point(
                i=i, q=q_samples[i, :], dq=dq_samples[i, :], ee_pose=ee_samples[i]
            )
            for i in range(replay_len)
        ]

    def _gain_schedule(
        self,
        point: TrajectoryPoint,
        source: DeburringTrajectoryPoint,
        to_stage: str,
        force_weight_scale: float | None = None,
    ) -> list[DeburringTrajectoryPoint]:
        """Holds the robot still at `point` while blending the weights from
        those of `source` to those of `to_stage`. The force weights are
        multiplied by `force_weight_scale` if not None."""
        n = int(
            np.ceil(
                self._params.weights.schedule.interpolation_time / self._params.ocp_dt
            )
        )
        hold = copy.copy(point)
        hold.robot_velocity = np.zeros(self._nv)
        hold.robot_acceleration = np.zeros(self._nv)
        # Blend from the stage of `source` if it holds plain stage weights,
        # otherwise from its weights at planning time.
        blend_from = source.stage if source.blend_alpha is None else None
        w_from = source.weights
        if blend_from is not None:
            w_from = self._path_generators[blend_from]["weights"]
        w_to = self._path_generators[to_stage]["weights"]
        return [
            DeburringTrajectoryPoint(
                point=copy.copy(hold),
                weights=_scale_force_weights(
                    interpolate_weights(w_from, w_to, i / n), force_weight_scale
                ),
                stage=to_stage,
                blend_from=blend_from,
                blend_alpha=i / n,
                force_weight_scale=force_weight_scale,
            )
            for i in range(n)
        ]

    def _stationary_copy(
        self, wp: DeburringTrajectoryPoint
    ) -> DeburringTrajectoryPoint:
        hold = copy.deepcopy(wp)
        # hold.spindle_speed = None
        hold.point.robot_velocity = np.zeros(self._nv)
        hold.point.robot_acceleration = np.zeros(self._nv)
        return hold

    def _insert_sequence_to_buffer(
        self,
        generator_name: str,
        q: npt.ArrayLike,
        T_target: pin.SE3,
        T_init: pin.SE3,
        # spindle_start: float | None = None,
        # spindle_end: float | None = None,
    ) -> int:
        """Appends the gain scheduling and the path of a generator to the buffer.

        Args:
            generator_name (str): Stage of the motion.
            q (npt.ArrayLike): Configuration at the start of the path.
            T_target (pin.SE3): Tool pose at the end of the path.
            T_init (pin.SE3): Tool pose at the start of the path.
            spindle_start (float | None): Spindle speed set at the first point.
            spindle_end (float | None): Spindle speed set at the last point.

        Returns:
            int: Number of points added to the buffer.
        """
        generator = self._path_generators[generator_name]
        with self._trajectory_buffer_lock:
            last = self._trajectory_buffer[-1]

        # The force weight of the deburring stage is ramped by its own profile,
        # with the force reference at zero (see TiagoMetalDeburringPathGenerator).
        # It stays at zero while blending the other weights into and out of it.
        contact = STAGE_CONTACT in (generator_name, last.stage)
        weighted_trajectory = self._gain_schedule(
            last.point,
            last,
            generator_name,
            force_weight_scale=0.0 if contact else None,
        )
        trajectory = generator["generator"].get_path(q, T_target, T_init=T_init)
        force_weight_scales = [None] * len(trajectory)
        position_weight_scales = [None] * len(trajectory)
        release_backoffs = [None] * len(trajectory)
        if generator_name == STAGE_CONTACT:
            release_backoffs = [
                None if np.isnan(b) else float(b)
                for b in generator["generator"].compute_release_backoffs()
            ]
            force_weight_scales = list(
                generator["generator"].compute_force_weight_scales()
            )
            position_weight_scales = list(
                generator["generator"].compute_position_weight_scales()
            )
        if len(trajectory) > 0:
            # Stop at the end of each stage to avoid bumps when switching stages.
            trajectory[-1].robot_velocity = np.zeros(self._nv)
            trajectory[-1].robot_acceleration = np.zeros(self._nv)
            transition = self._create_pose_transition_points(
                last.point, trajectory[0], generator_name
            )
            trajectory = transition + trajectory
            force_weight_scales = [0.0 if contact else None] * len(
                transition
            ) + force_weight_scales
            position_weight_scales = [None] * len(transition) + position_weight_scales
            release_backoffs = [None] * len(transition) + release_backoffs
        # Release: first point where the position weight rises from zero.
        latch_index = next(
            (
                i
                for i in range(1, len(position_weight_scales))
                if position_weight_scales[i - 1] == 0.0
                and (position_weight_scales[i] or 0.0) > 0.0
            ),
            None,
        )
        weighted_trajectory += [
            DeburringTrajectoryPoint(
                point=p,
                weights=_scale_force_weights(
                    copy.copy(generator["weights"]), scale, position_scale
                ),
                stage=generator_name,
                force_weight_scale=scale,
                position_weight_scale=position_scale,
                latch_release_pose=i == latch_index,
                release_backoff=backoff,
            )
            for i, (p, scale, position_scale, backoff) in enumerate(
                zip(
                    trajectory,
                    force_weight_scales,
                    position_weight_scales,
                    release_backoffs,
                    strict=True,
                )
            )
        ]
        # if weighted_trajectory and self._params.spindle.enabled:
        # weighted_trajectory[0].spindle_speed = spindle_start
        # weighted_trajectory[-1].spindle_speed = spindle_end

        with self._trajectory_buffer_lock:
            if self._cancel_requested.is_set():
                return 0
            self._trajectory_buffer.extend(weighted_trajectory)
        return len(weighted_trajectory)

    def _hold_last_published_point(self, at_measured: bool = False) -> None:
        """Replaces the buffer with the last point sent to the MPC, so that it
        holds the robot. The buffer lock must be held by the caller.

        Args:
            at_measured (bool): Hold at the measured configuration instead.
                The last published point can be far ahead of the robot.
        """
        self._trajectory_buffer.clear()
        if self._last_published is None:
            return
        hold = self._stationary_copy(self._last_published)
        if at_measured and self._ik is not None:
            try:
                q = self._get_remapped_joints()
                hold.point.robot_configuration = q
                hold.point.end_effector_poses = {
                    self._tool_frame_id_name: self._ik.fk(q)
                }
            except RuntimeError as e:
                self.get_logger().error(f"Hold at the last published point: {e}")

        # As at the end of the deburring: unload the force reference to zero at
        # `force_rate_down` instead of stepping it, hold zero force for
        # `release_hold_time`, ramp the tool position weight back up, then ramp
        # the force weight down.
        metal = self._params.generators_params.metal_deburring_generator
        dt = self._params.ocp_dt
        forces = hold.point.forces or {}
        f_max = max((np.linalg.norm(f.linear) for f in forces.values()), default=0.0)
        gain = hold.force_weight_scale or 0.0
        position = (
            1.0 if hold.position_weight_scale is None else hold.position_weight_scale
        )

        def _append(
            force_scale: float,
            weight_scale: float | None,
            position_scale: float | None = None,
        ) -> None:
            wp = copy.deepcopy(hold)
            wp.point.forces = {k: f * force_scale for k, f in forces.items()}
            if weight_scale is not None:
                wp.force_weight_scale = weight_scale
            if position_scale is not None:
                wp.position_weight_scale = position_scale
            self._trajectory_buffer.append(wp)

        n = int(np.ceil(f_max / metal.force_rate_down / dt))
        for i in range(n):
            _append(1.0 - (i + 1) / n, None)
        if gain > 0.0:
            for _ in range(int(np.ceil(metal.release_hold_time / dt))):
                _append(0.0, None)
        if position < 1.0:
            n = max(
                1, int(np.ceil((1.0 - position) * metal.position_gain_ramp_time / dt))
            )
            for i in range(n):
                _append(0.0, None, position + (1.0 - position) * (i + 1) / n)
        if gain > 0.0:
            n = max(1, int(np.ceil(gain * metal.force_gain_ramp_time / dt)))
            for i in range(n):
                _append(0.0, gain * (1.0 - (i + 1) / n), 1.0)
        _append(0.0, 0.0 if gain > 0.0 else None, 1.0 if position < 1.0 else None)

    def _handle_targets(
        self, handle_name: str, q_reference: npt.ArrayLike
    ) -> tuple[pin.SE3, pin.SE3]:
        """Returns the tool poses at the grasp and pregrasp of a handle. The
        rotation around the tool axis is taken from `q_reference`."""
        handle = self._handles[handle_name]
        return handle_targets(
            self._T_pylone,
            handle["pose"],
            handle["clearance"],
            self._R_insert,
            self._ik.fk(np.asarray(q_reference)).rotation,
        )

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
            # Imported here as it pulls crocoddyl.
            from agimus_demo_07_tiago_pro_deburring_ported.planner.ocp.tiago_ocp_smoother import (
                create_ocp_smoother,
                parse_collision_pairs,
            )

            smth = gen_params.ocp_smoother
            trajectory_smoother = create_ocp_smoother(
                extra_collision_pairs=parse_collision_pairs(smth.extra_collision_pairs),
                robot_model=self._robot_model,
                robot_description=self._robot_description_sc,
                environment_description=self._ocp_environment_description(),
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
            handle_to_tool=self._R_insert,
            moving_joints=self._moving_joints,
            locked_joints=self._locked_joints(),
            security_margin=hpp_params.security_margin,
            approach_tool_margin=hpp_params.approach_tool_margin,
            max_attempts=hpp_params.max_attempts,
            max_iterations=hpp_params.max_iterations,
            shortcut_passes=hpp_params.shortcut_passes,
            logger=self.get_logger(),
        )
        self._registered_handles = set(planner.handles)
        self.get_logger().info(
            f"HPP graph built with handles: {sorted(self._registered_handles)}"
        )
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
            max_joint_velocity=np.array(params.max_joint_velocity),
        )
        self._path_generators[STAGE_FREE]["generator"] = self._hpp_generator
        if params.visualization.use_ocp_smoother_viser:
            try:
                self._start_ocp_smoother_viser(
                    trajectory_smoother
                    if gen_params.trajectory_smoother == "ocp"
                    else None
                )
            except Exception as e:
                self.get_logger().warn(f"Failed to start the OCP smoother viewer: {e}")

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

    def _start_ocp_smoother_viser(self, ocp_smoother) -> None:
        """Viser window of the collision model and pairs of the OCP smoother.

        Args:
            ocp_smoother: The OCP smoother in use, None if HPP paths are not
                smoothed: the window then builds the model the smoother would use.
        """
        from agimus_demo_07_tiago_pro_deburring_ported.debug.ocp_smoother_collision_viser import (
            OCPSmootherCollisionViser,
            smoother_robot_models,
        )
        from agimus_demo_07_tiago_pro_deburring_ported.planner.ocp.tiago_ocp_smoother import (
            parse_collision_pairs,
        )

        smth = self._params.generators_params.ocp_smoother
        if ocp_smoother is not None:
            robot_models = ocp_smoother._optimizer._robot_models
        else:
            robot_models = smoother_robot_models(
                self._robot_description_sc,
                self._ocp_environment_description(),
                self._moving_joints,
            )
        viewer = OCPSmootherCollisionViser(
            robot_models=robot_models,
            robot_collision_links=list(smth.robot_collision_links),
            environment_links=list(smth.environment_links),
            extra_collision_pairs=parse_collision_pairs(smth.extra_collision_pairs),
            collision_distance=smth.collision_distance,
            locked_joints=self._locked_joints(),
            smoother_enabled=ocp_smoother is not None,
            optimizer_ocp_dt=smth.optimizer_ocp_dt,
            port=self._params.visualization.ocp_smoother_viser_port,
            logger=self.get_logger(),
        )
        if ocp_smoother is not None:
            ocp_smoother._optimizer.solve_callback = viewer.on_ocp_solved
        self._hpp_generator.path_callback = viewer.on_path
        self._ocp_smoother_viser = viewer

    def _update_metal_generator(self) -> None:
        metal = self._params.generators_params.metal_deburring_generator
        self._path_generators[STAGE_CONTACT]["generator"] = (
            TiagoMetalDeburringPathGenerator(
                robot_model=self._robot_model,
                ocp_dt=self._params.ocp_dt,
                force_gain_ramp_time=metal.force_gain_ramp_time,
                position_gain_ramp_time=metal.position_gain_ramp_time,
                contact_force=metal.contact_force,
                deburring_time=metal.deburring_time,
                deburring_force=metal.deburring_force,
                force_rate_up=metal.force_rate_up,
                force_rate_down=metal.force_rate_down,
                release_hold_time=metal.release_hold_time,
                release_backoff_time=metal.release_backoff_time,
                settle_time=metal.settle_time,
                tool_frame_id=self._tool_frame_id_name,
                measurement_frame_id=self._params.measurement_frame_id,
            )
        )

    def _initialization_watchdog_cb(self) -> None:
        self._update_params()

        for topic_name, obj in (
            (self._robot_description_sub.topic, self._robot_model),
            (self._environment_description_sub.topic, self._environment_description),
            (self._robot_description_sc_sub.topic, self._robot_description_sc),
            (self._joint_states_sub.topic, self._joint_states),
            # Not /mpc_buffer_size: agimus_controller only publishes it once
            # the LFC is active and the MPC runs, which needs the points this
            # node streams. The buffer is assumed empty until then.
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
                self.get_logger().error(
                    f"Failed to initialize generators! Reason: {str(e)}"
                )
                raise e

        # The pylone pose is hardcoded, see PYLONE_POSE_XYZQUAT.
        self._hpp_generator.update_deburred_object_pose(self._T_pylone)

        self._node_initialized = True
        self.get_logger().info("Node initialized.", once=True)

        with self._trajectory_buffer_lock:
            if len(self._trajectory_buffer) <= 1 and not self._waiting_for_planner:
                self.get_logger().info(
                    "Waiting for goal to be set via action...",
                    throttle_duration_sec=5.0,
                )

    def _goal_callback(self, goal_request) -> GoalResponse:
        if not self._node_initialized:
            self.get_logger().error(
                "Unable to start planning. The node is not initialized yet!"
            )
            return GoalResponse.REJECT
        if self._waiting_for_planner:
            self.get_logger().error(
                "Unable to start planning. Waiting for the planner!"
            )
            return GoalResponse.REJECT
        with self._trajectory_buffer_lock:
            if len(self._trajectory_buffer) > 1:
                self.get_logger().error(
                    "Unable to accept new goals. Still executing previous one!"
                )
                return GoalResponse.REJECT
        name = goal_request.handle_name
        if name != TUCK_HANDLE and name not in self._registered_handles:
            self.get_logger().error(
                f"Invalid handle name '{name}'. Registered handles: "
                f"{sorted(self._registered_handles)} (or '{TUCK_HANDLE}')."
            )
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _) -> CancelResponse:
        self.get_logger().info("Trajectory execution was canceled.")
        with self._trajectory_buffer_lock:
            self._cancel_requested.set()
            self._release_anchor = None
            self._hold_last_published_point(at_measured=True)
            # The MPC starts a new reference trajectory when the ids go back
            # and drops the points it already queued, so it goes straight to
            # the hold point.
            self._next_mpc_input_id = 0
            # Points queued in the MPC are dropped, do not wait for an update
            # of /mpc_buffer_size to send the hold point.
            self._buffer_size = 0
        # self._stop_spindle()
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

    # def _publish_spindle(self, speed: float) -> None:
    # self._spindle_pub.publish(Float64MultiArray(data=[float(speed)]))
    # self.get_logger().info(f"Spindle speed -> {float(speed):g}")

    # def _schedule_spindle(self, speed: float, delay: float) -> None:
    # timer = threading.Timer(max(delay, 0.0), self._publish_spindle, args=(speed,))
    # timer.daemon = True
    # self._spindle_timers = [t for t in self._spindle_timers if t.is_alive()]
    # self._spindle_timers.append(timer)
    # timer.start()

    # def _stop_spindle(self) -> None:
    # for t in self._spindle_timers:
    # t.cancel()
    # self._spindle_timers = []
    # if self._params.spindle.enabled:
    # self._publish_spindle(0.0)

    def _initial_trajectory_matches(
        self, trajectory_filename: Path, robot_configuration: npt.ArrayLike
    ) -> bool:
        """Returns True if the trajectory stored in `trajectory_filename`
        starts close enough to `robot_configuration` to be replayed."""
        try:
            with open(trajectory_filename, "rb") as f:
                trajectory = pickle.load(f)
            q_saved = np.asarray(trajectory[0].robot_configuration)
        except Exception as e:
            self.get_logger().warn(
                f"Cannot read '{trajectory_filename}': {e}. Replanning."
            )
            return False
        error = float(np.max(np.abs(q_saved - np.asarray(robot_configuration))))
        if error > MAX_INITIAL_CONFIGURATION_ERROR:
            self.get_logger().info(
                f"Robot is {error:.3f} rad away from the start of '{trajectory_filename}' "
                f"(max {MAX_INITIAL_CONFIGURATION_ERROR} rad). Replanning."
            )
            return False
        return True

    def _plan_free_motion(
        self, handle_name: str, robot_configuration: npt.ArrayLike
    ) -> list[TrajectoryPoint]:
        """Plans the motion to the pregrasp of a handle, or to the tuck
        configuration, or loads it from the precomputed trajectories.

        The first motion after the start of the node is stored as
        `none_to_<handle>.pickle`. As the initial configuration is not a
        handle, that file is only reused if the robot starts within
        `MAX_INITIAL_CONFIGURATION_ERROR` of the configuration it was planned
        from; otherwise it is replanned and overwritten."""
        trajectory_filename = None
        compute_new_trajectory = True
        if self._use_precomputed_trajectories:
            trajectory_filename = (
                self._trajectories_folder
                / f"{self._last_handle}_to_{handle_name}.pickle"
            )
            compute_new_trajectory = not trajectory_filename.is_file()
            if not compute_new_trajectory and self._last_handle == "none":
                compute_new_trajectory = not self._initial_trajectory_matches(
                    trajectory_filename, robot_configuration
                )

        if compute_new_trajectory:
            if handle_name == TUCK_HANDLE:
                trajectory = self._hpp_generator.get_path_to_configuration(
                    robot_configuration,
                    np.array(self._params.tuck.right_arm),
                    TUCK_HANDLE,
                )
            else:
                trajectory = self._hpp_generator.get_path(
                    robot_configuration, None, handle_name
                )
            if self._use_precomputed_trajectories:
                self.get_logger().info(f"Saving new trajectory: {trajectory_filename}")
                with open(trajectory_filename, "wb") as f:
                    pickle.dump(trajectory, f, protocol=pickle.HIGHEST_PROTOCOL)
        else:
            self.get_logger().info(
                f"Loading trajectory from a file: {trajectory_filename}"
            )
            with open(trajectory_filename, "rb") as f:
                trajectory = pickle.load(f)
            # Grasp configurations are not stored with the trajectory.
            self._hpp_generator.last_pregrasp_configuration = None
            self._hpp_generator.last_grasp_configuration = None
            # Recorded trajectories go through the same smoother as freshly
            # planned ones (e.g. smooth_with_ocp:=true). The file is left
            # unchanged.
            if self._hpp_generator.has_smoother and len(trajectory) > 1:
                smoother = self._params.generators_params.trajectory_smoother
                self.get_logger().info(
                    f"Smoothing the loaded trajectory with the '{smoother}' smoother..."
                )
                start = time.perf_counter()
                trajectory = self._hpp_generator.smooth_trajectory(
                    trajectory, f"{self._last_handle} to '{handle_name}' (precomputed)"
                )
                self.get_logger().info(
                    f"Loaded trajectory smoothed in {time.perf_counter() - start:.2f} s "
                    f"({len(trajectory)} points)."
                )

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

    def _plan_approach(self, handle_name: str) -> int:
        """Plans the free motion and adds it to the buffer.

        The motion starts from the reference the MPC currently holds, which
        avoids a jump of the reference by the tracking error. Without a held
        reference it starts from the measured configuration.

        Returns:
            int: Number of points added to the buffer.
        """
        trajectory = self._plan_free_motion(handle_name, self._get_remapped_joints())

        with self._trajectory_buffer_lock:
            held = (
                self._trajectory_buffer[0]
                if len(self._trajectory_buffer) == 1
                else None
            )
        if held is not None:
            q_start = np.asarray(held.point.robot_configuration)
        else:
            q_start = self._get_remapped_joints()

        # Slow linear interpolation to the start of the planned trajectory.
        q0 = trajectory[0].robot_configuration
        dt = self._params.ocp_dt
        n_interp = np.ceil(
            np.abs(q0 - q_start) / np.asarray(self._params.max_joint_velocity) / dt
        )
        n_interp = int(np.max(np.append(n_interp, 2)) * 2.5)
        interpolated = np.linspace(q_start, q0, n_interp)
        trajectory = [
            self._create_trajectory_point(i, interpolated[i, :])
            for i in range(n_interp)
        ] + trajectory

        weights = self._path_generators[STAGE_FREE]["weights"]
        weighted_trajectory = [
            DeburringTrajectoryPoint(
                point=p, weights=copy.copy(weights), stage=STAGE_FREE
            )
            for p in trajectory
        ]
        if held is not None and held.weights != weights:
            weighted_trajectory = (
                self._gain_schedule(trajectory[0], held, STAGE_FREE)
                + weighted_trajectory
            )

        with self._trajectory_buffer_lock:
            if self._cancel_requested.is_set():
                return 0
            self._trajectory_buffer.extend(weighted_trajectory)
        return len(weighted_trajectory)

    def _plan_deburring(
        self,
        handle_name: str,
        q: npt.ArrayLike,
        q_pregrasp: npt.ArrayLike | None,
        q_grasp: npt.ArrayLike | None,
    ) -> int:
        """Adds insertion, deburring and retraction to the buffer.

        Args:
            handle_name (str): Handle to deburr.
            q (npt.ArrayLike): Configuration at the pregrasp.
            q_pregrasp (npt.ArrayLike | None): Pregrasp configuration found by HPP.
            q_grasp (npt.ArrayLike | None): Grasp configuration found by HPP.

        Returns:
            int: Number of points added to the buffer.
        """
        T_handle, T_pregrasp = self._handle_targets(handle_name, q)
        if q_grasp is not None:
            mismatch = np.linalg.norm(
                self._ik.fk(q_grasp).translation - T_handle.translation
            )
            if mismatch > MAX_GRASP_MISMATCH:
                raise RuntimeError(
                    f"Grasp found by HPP is {mismatch * 1e3:.1f} mm away from the "
                    "handle pose computed from the SRDF. Check "
                    "`hpp_handle_to_ee_rot` and the pylone TF."
                )

        def last_configuration() -> npt.ArrayLike:
            with self._trajectory_buffer_lock:
                return self._trajectory_buffer[-1].point.robot_configuration

        insert_generator = self._path_generators[STAGE_INSERT]["generator"]
        n_points = 0

        # Insert into the hole
        insert_generator.set_end_configuration(q_grasp)
        n_points += self._insert_sequence_to_buffer(
            STAGE_INSERT, q, T_handle, T_pregrasp
        )
        self.get_logger().info(
            f"Insertion line error: {insert_generator.max_line_error * 1e3:.2f} mm"
        )
        # Deburr. The spindle spins up during the gain scheduling and stops
        # once the force is unloaded.
        n_points += self._insert_sequence_to_buffer(
            STAGE_CONTACT,
            last_configuration(),
            T_handle,
            T_pregrasp,
            # spindle_start=self._params.spindle.speed,
            # spindle_end=0.0,
        )
        # Retract from the hole
        insert_generator.set_end_configuration(
            q_pregrasp if q_pregrasp is not None else q
        )
        n_points += self._insert_sequence_to_buffer(
            STAGE_INSERT, last_configuration(), T_pregrasp, T_handle
        )
        return n_points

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

        request = goal_handle.request
        handle_name = request.handle_name
        is_tuck = handle_name == TUCK_HANDLE
        self.get_logger().info(f"Received new goal handle point: {handle_name}")
        self._cancel_requested.clear()
        with self._trajectory_buffer_lock:
            self._release_anchor = None

        feedback_msg = DeburringPlanner.Feedback()
        feedback_msg.progress = 0.0
        feedback_msg.planing = True
        goal_handle.publish_feedback(feedback_msg)

        initial_trajectory_len = 0
        self._waiting_for_planner = True
        try:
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
            if request.do_plan or is_tuck:
                initial_trajectory_len += self._plan_approach(handle_name)
                q_pregrasp = self._hpp_generator.last_pregrasp_configuration
                q_grasp = self._hpp_generator.last_grasp_configuration

            if request.do_insertion and not is_tuck:
                if request.do_plan:
                    with self._trajectory_buffer_lock:
                        q = np.asarray(
                            self._trajectory_buffer[-1].point.robot_configuration
                        )
                else:
                    q = self._get_remapped_joints()
                    with self._trajectory_buffer_lock:
                        if len(self._trajectory_buffer) == 0:
                            self._trajectory_buffer.append(
                                DeburringTrajectoryPoint(
                                    point=self._create_trajectory_point(0, q),
                                    weights=copy.copy(
                                        self._path_generators[STAGE_FREE]["weights"]
                                    ),
                                    stage=STAGE_FREE,
                                )
                            )
                initial_trajectory_len += self._plan_deburring(
                    handle_name, q, q_pregrasp, q_grasp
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

        # The MPC still has points queued when the local buffer is empty.
        if not self._wait_until_settled(goal_handle):
            goal_handle.canceled()
            return DeburringPlanner.Result()

        self._last_handle = handle_name
        goal_handle.succeed()
        return DeburringPlanner.Result()

    def _wait_until_settled(
        self,
        goal_handle,
        velocity_threshold: float = 0.02,
        still_duration: float = 0.5,
        timeout: float = 10.0,
    ) -> bool:
        """Waits for the MPC to reach the last point sent and for the robot to
        stop.

        Args:
            goal_handle: Goal being executed.
            velocity_threshold (float): Joint velocity [rad/s] below which the
                robot is considered still.
            still_duration (float): Time [s] the robot has to stay still.
            timeout (float): Time [s] after the end of the trajectory after
                which the robot is considered settled anyway.

        Returns:
            bool: False if the goal was canceled meanwhile.
        """
        start = time.monotonic()
        queued = self._buffer_size * self._params.ocp_dt
        still_since = None
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return False
            now = time.monotonic()
            if now - start >= queued:
                v = self._get_joint_velocities()
                if v is not None and np.max(np.abs(v)) < velocity_threshold:
                    still_since = still_since or now
                    if now - still_since >= still_duration:
                        return True
                else:
                    still_since = None
            if now - start > queued + timeout:
                self.get_logger().warn(
                    f"Robot not settled {timeout:.0f} s after the end of the "
                    "trajectory, reporting success anyway."
                )
                return True
            time.sleep(0.05)
        return True

    def _to_mpc_msg(self, wp: DeburringTrajectoryPoint) -> MpcInput:
        # Weights of tagged points follow the current `weights.*` parameters.
        if wp.stage is not None:
            wp = copy.copy(wp)
            wp.weights = self._point_weights(
                wp, self._stage_weights_at(self._next_mpc_input_id)
            )
        msg = weighted_traj_point_to_mpc_msg(wp)
        msg.id = self._next_mpc_input_id
        self._next_mpc_input_id += 1
        # agimus_controller takes ee_inputs[0] as the end effector frame.
        msg.ee_inputs = sorted(
            msg.ee_inputs, key=lambda e: e.frame_id != self._tool_frame_id_name
        )
        return msg

    def _latch_release_anchor(self, wp: DeburringTrajectoryPoint) -> None:
        """Latches the release anchor: the measured tool position, with the
        insertion axis (z of the planned tool pose) and the backoff distance.

        From then on the tool position reference is the anchor moved back along
        the axis by the `release_backoff` of the point (0 while the position
        weight comes back and the contact model is switched off: no motion is
        requested, then a slow backoff in free space), and never deeper than
        the fully backed off anchor for the following points (retraction).
        Tracking the planned target instead, deeper than where the tool stopped
        on the part, would push the tool into the part again. The buffer lock
        must be held.
        """
        pose = (wp.point.end_effector_poses or {}).get(self._tool_frame_id_name)
        if pose is None or self._ik is None:
            return
        try:
            measured = self._ik.fk(self._get_remapped_joints())
        except RuntimeError as e:
            self.get_logger().error(f"Release anchor not set: {e}")
            return
        axis = pose.rotation[:, 2]
        metal = self._params.generators_params.metal_deburring_generator
        distance = metal.release_backoff_distance
        self._release_anchor = (measured.translation.copy(), axis, distance)
        self.get_logger().info(
            "Release: tool position reference anchored at the measured tool pose "
            f"({float(np.dot(pose.translation - measured.translation, axis)) * 1e3:.1f} mm "
            f"short of the planned target), then backed off by {distance * 1e3:.1f} mm "
            f"over {metal.release_backoff_time:.1f} s once the contact is released."
        )

    def _apply_release_anchor(
        self, wp: DeburringTrajectoryPoint
    ) -> DeburringTrajectoryPoint:
        """Returns `wp`, or a copy with its tool position reference set from the
        release anchor (see _latch_release_anchor): at the anchor moved back by
        `wp.release_backoff` of the backoff distance if set, otherwise the
        planned reference if not deeper than the fully backed off anchor."""
        poses = wp.point.end_effector_poses or {}
        pose = poses.get(self._tool_frame_id_name)
        if self._release_anchor is None or pose is None:
            return wp
        anchor, axis, distance = self._release_anchor
        if wp.release_backoff is not None:
            new_pose = pin.SE3(
                pose.rotation, anchor - wp.release_backoff * distance * axis
            )
        else:
            new_pose = limit_depth(pose, anchor - distance * axis, axis)
            if new_pose is pose:
                return wp
        wp = copy.copy(wp)
        wp.point = copy.copy(wp.point)
        wp.point.end_effector_poses = {**poses, self._tool_frame_id_name: new_pose}
        return wp

    def _publish_mpc_input_cb(self) -> None:
        """Tops up the MPC buffer to `ocp_buffer_size` points, as the planner
        of demo 07 for the Panda.

        While paused, the buffer is not consumed and the last published point
        is sent instead. The MPC plays the points back on its clock, so it has
        to keep receiving points to resume where it stopped.
        """
        # Applies weights changed online, e.g. with the rqt weights plugin.
        try:
            self._update_params()
        except ParameterException:
            pass  # Logged by _update_params.

        if self._buffer_size >= self._params.ocp_buffer_size:
            return
        n_points = self._params.ocp_buffer_size - self._buffer_size
        paused = self._execution_paused

        def _get_traj_point() -> DeburringTrajectoryPoint:
            if paused:
                return self._stationary_copy(self._last_published)
            if len(self._trajectory_buffer) == 1:
                wp = self._trajectory_buffer[0]
            else:
                wp = self._trajectory_buffer.popleft()
            if wp.latch_release_pose and self._release_anchor is None:
                self._latch_release_anchor(wp)
            wp = self._apply_release_anchor(wp)
            self._last_published = wp
            return wp

        with self._trajectory_buffer_lock:
            if paused and self._last_published is None:
                return
            if not paused and not self._trajectory_buffer:
                return
            messages = [self._to_mpc_msg(_get_traj_point()) for _ in range(n_points)]

        if self._mpc_target_pose is not None:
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
