"""HPP free-motion generator for TIAGo Pro.

Reimplementation of agimus_demo_07_deburring's HPPPathGenerator on top of
the pyhpp based `TiagoHPPPlanner` (the Panda version uses the legacy CORBA API).
Same interface: `get_path(q0, T_final, handle_name)` returns trajectory points
of the approach to the pregrasp of `handle_name`. Additionally exposes the
grasp configuration found by HPP and a motion to an arbitrary configuration
(used for tuck).
"""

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
        self._trajectory_smoother = trajectory_smoother
        self.last_pregrasp_configuration: npt.ArrayLike | None = None
        self.last_grasp_configuration: npt.ArrayLike | None = None

    def update_deburred_object_pose(self, T_deburred_object: pin.SE3) -> None:
        self._planner.update_object_pose(T_deburred_object)
        # The environment published to the OCP smoother already contains the
        # object at its pose (environment.urdf.xacro), so the smoother is not
        # updated here, unlike the Panda demo.

    def get_path(
        self,
        q0: npt.ArrayLike,
        T_final: pin.SE3,
        handle_name: str,
        T_init: pin.SE3 | None = None,
    ) -> list[TrajectoryPoint]:
        # `T_final` is not used: rotation around the tool axis is free in HPP,
        # so the terminal pose of the smoother is FK of the pregrasp found by HPP.
        path, qpg, qg = self._planner.plan_to_handle(np.asarray(q0), handle_name)
        self.last_pregrasp_configuration = qpg
        self.last_grasp_configuration = qg
        return self._path_to_points(path)

    def get_path_to_configuration(
        self, q0: npt.ArrayLike, q_goal: npt.ArrayLike, label: str
    ) -> list[TrajectoryPoint]:
        path = self._planner.plan_to_config(np.asarray(q0), np.asarray(q_goal), label)
        self.last_pregrasp_configuration = None
        self.last_grasp_configuration = None
        return self._path_to_points(path)

    def _path_to_points(self, path) -> list[TrajectoryPoint]:
        trajectory = self._planner.sample_path(
            path, self._ocp_dt, self._slowdown_factor
        )
        pin.framesForwardKinematics(self._robot_model, self._robot_data, trajectory[-1])
        T_final = copy.copy(self._robot_data.oMf[self._tool_frame_id_pin_frame])
        velocities = None
        if self._trajectory_smoother is not None:
            opt_trajectory, opt_velocities, _ = self._trajectory_smoother(
                trajectory, T_final
            )
            if opt_trajectory is not None:
                trajectory, velocities = opt_trajectory, opt_velocities
        if velocities is None:
            velocities = np.gradient(trajectory, axis=0) / self._ocp_dt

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
                # DAMSoftContactAugmentedFwdDynamics expects a force on every point.
                forces={self._measurement_frame_id: pin.Force.Zero()},
                end_effector_poses={
                    self._tool_frame_id_name: copy.copy(
                        self._robot_data.oMf[self._tool_frame_id_pin_frame]
                    )
                },
            )

        return [_create_trajectory_point(i) for i in range(trajectory.shape[0])]
