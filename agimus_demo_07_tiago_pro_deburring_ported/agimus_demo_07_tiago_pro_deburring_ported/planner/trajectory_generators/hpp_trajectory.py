import copy

import numpy as np
import numpy.typing as npt
import pinocchio as pin
from agimus_controller.trajectory import TrajectoryPoint

from agimus_demo_07_deburring.planner.trajectory_generators.trajectory_generator import (
    JointSpaceMotionGenerator,
)
from agimus_demo_07_deburring.planner.trajecory_smoothers.trajectory_smoother import (
    GenericTrajectorySmoother,
)

from agimus_demo_07_tiago_pro_deburring_ported.planner.hpp.tiago_hpp_planner import (
    TiagoHPPPlanner,
)


class TiagoHPPPathGenerator(JointSpaceMotionGenerator):
    def __init__(
        self,
        planner: TiagoHPPPlanner,
        robot_model: pin.Model,
        ocp_dt: float,
        tool_frame_id: str,
        measurement_frame_id: str,
        slowdown_factor: float,
        trajectory_smoother: GenericTrajectorySmoother | None,
        max_joint_velocity: npt.ArrayLike | None = None,
    ) -> None:
        if slowdown_factor <= 0:
            raise ValueError("slowdown_factor must be positive")
        self._planner = planner
        self._robot_model = robot_model
        self._robot_data = robot_model.createData()
        self._nv = robot_model.nv
        self._ocp_dt = ocp_dt
        self._tool_frame_id_name = tool_frame_id
        self._tool_frame_id_pin_frame = robot_model.getFrameId(tool_frame_id)
        self._measurement_frame_id = measurement_frame_id
        self._slowdown_factor = slowdown_factor
        self._max_joint_velocity = (
            None if max_joint_velocity is None else np.asarray(max_joint_velocity)
        )
        self._trajectory_smoother = trajectory_smoother
        # Called with (sampled HPP path, label) once a path is smoothed, used by
        # the debug viewer.
        self.path_callback = None
        self._label = ""
        self.last_pregrasp_configuration: npt.ArrayLike | None = None
        self.last_grasp_configuration: npt.ArrayLike | None = None

    def update_deburred_object_pose(self, T_deburred_object: pin.SE3) -> None:
        # The OCP smoother needs no update: the object is part of the
        # environment description it was built from.
        self._planner.update_object_pose(T_deburred_object)

    def get_path(
        self,
        q0: npt.ArrayLike,
        T_final: pin.SE3,
        handle_name: str,
        T_init: pin.SE3 | None = None,
    ) -> list[TrajectoryPoint]:
        # `T_final` is ignored: the pregrasp found by HPP (full 6D handle) is the
        # reference.
        path, qpg, qg = self._planner.plan_to_handle(np.asarray(q0), handle_name)
        self._label = f"approach to '{handle_name}'"
        self.last_pregrasp_configuration = qpg
        self.last_grasp_configuration = qg
        return self._path_to_points(path)

    def get_path_to_configuration(
        self, q0: npt.ArrayLike, q_goal: npt.ArrayLike, label: str
    ) -> list[TrajectoryPoint]:
        path = self._planner.plan_to_config(np.asarray(q0), np.asarray(q_goal), label)
        self._label = label
        self.last_pregrasp_configuration = None
        self.last_grasp_configuration = None
        return self._path_to_points(path)

    @property
    def has_smoother(self) -> bool:
        return self._trajectory_smoother is not None

    def smooth_trajectory(
        self, points: list[TrajectoryPoint], label: str
    ) -> list[TrajectoryPoint]:
        """Smooths an existing trajectory (e.g. loaded from the precomputed
        trajectories) as a freshly planned HPP path would be: its
        configurations go through the trajectory smoother, the end effector
        poses and velocities are recomputed."""
        self._label = label
        trajectory = np.array([np.asarray(p.robot_configuration) for p in points])
        return self._smooth_and_convert(trajectory)

    def _path_to_points(self, path) -> list[TrajectoryPoint]:
        trajectory = self._planner.sample_path(
            path, self._ocp_dt, self._slowdown_factor, self._max_joint_velocity
        )
        return self._smooth_and_convert(trajectory)

    def _smooth_and_convert(self, trajectory: npt.NDArray) -> list[TrajectoryPoint]:
        """Runs the trajectory smoother, if any, on sampled configurations and
        converts the result to trajectory points."""
        pin.framesForwardKinematics(self._robot_model, self._robot_data, trajectory[-1])
        T_final = copy.copy(self._robot_data.oMf[self._tool_frame_id_pin_frame])
        hpp_trajectory = trajectory
        velocities = None
        if self._trajectory_smoother is not None:
            opt_trajectory, opt_velocities, _ = self._trajectory_smoother(
                trajectory, T_final
            )
            if opt_trajectory is not None:
                trajectory, velocities = opt_trajectory, opt_velocities
        if velocities is None:
            velocities = np.gradient(trajectory, axis=0) / self._ocp_dt
        if self.path_callback is not None:
            try:
                self.path_callback(hpp_trajectory, self._label)
            except Exception as e:
                print(f"HPP path callback failed: {e}", flush=True)

        def _create_trajectory_point(i: int) -> TrajectoryPoint:
            q = trajectory[i, :]
            pin.framesForwardKinematics(self._robot_model, self._robot_data, q)
            return TrajectoryPoint(
                id=i,
                time_ns=0,
                robot_configuration=q,
                robot_velocity=velocities[i, :],
                robot_acceleration=np.zeros(self._nv),
                robot_effort=np.zeros(self._nv),
                # The soft contact OCP expects a force on every point.
                forces={self._measurement_frame_id: pin.Force.Zero()},
                end_effector_poses={
                    self._tool_frame_id_name: copy.copy(
                        self._robot_data.oMf[self._tool_frame_id_pin_frame]
                    )
                },
            )

        return [_create_trajectory_point(i) for i in range(trajectory.shape[0])]
