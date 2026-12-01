"""Linear insertion / retraction of the tool for TIAGo Pro.

Port of agimus_demo_07_deburring's GraspPathGenerator: the tool frame moves on
a straight Cartesian line from `T_init` to `T_final` (translation lerp,
rotation slerp) with a jerk-limited S-curve speed profile, starting and ending
at rest. Differences, reused from the fixed TIAGo demo (`_sample_linear`):

* the last joint is not rotated (on TIAGo the tool is a separate spindle and
  the tool joint is locked),
* the joint reference of every point is IK of the line pose, pulled toward
  the joint space interpolation between `q0` and `q_end`, so the joint
  reference stays consistent with the tool target,
* `s_curve_profile` ends at rest also for short (~cm) moves.
"""

import numpy as np
import numpy.typing as npt
import pinocchio as pin
from agimus_controller.trajectory import TrajectoryPoint

from agimus_demo_07_deburring.planner.trajectory_generators.trajectory_generator import (
    GenericTrajectoryGenerator,
)

from agimus_demo_07_tiago_pro_deburring_ported.planner.trajectory_generators.utils import (
    ArmIK,
    interpolate_se3,
    s_curve_profile,
)


class TiagoGraspPathGenerator(GenericTrajectoryGenerator):
    def __init__(
        self,
        robot_model: pin.Model,
        ik: ArmIK,
        ocp_dt: float,
        linear_vel: float,
        linear_acc: float,
        linear_jerk: float,
        tool_frame_id: str,
        measurement_frame_id: str,
    ) -> None:
        self._nv = robot_model.nv
        self._ik = ik
        self._ocp_dt = ocp_dt
        self._linear_vel = linear_vel
        self._linear_acc = linear_acc
        self._linear_jerk = linear_jerk
        self._tool_frame_id_name = tool_frame_id
        self._measurement_frame_id = measurement_frame_id
        self._q_end: npt.ArrayLike | None = None
        self.max_line_error = 0.0

    def set_end_configuration(self, q_end: npt.ArrayLike | None) -> None:
        """Joint configuration expected at `T_final` (e.g. grasp configuration
        found by HPP). Used as the null space reference of the IK; if None, the
        IK of `T_final` from the start configuration is used."""
        self._q_end = None if q_end is None else np.asarray(q_end, dtype=float)

    def get_path(
        self,
        q0,
        T_final: pin.SE3,
        handle_name: str | None = None,
        T_init: pin.SE3 | None = None,
    ) -> list[TrajectoryPoint]:
        q0 = np.asarray(q0, dtype=float)
        T0 = self._ik.fk(q0) if T_init is None else T_init
        q1 = self._q_end if self._q_end is not None else self._ik.solve(T_final, q0)

        dist = float(np.linalg.norm(T_final.translation - T0.translation))
        s = s_curve_profile(
            dist, self._linear_vel, self._linear_acc, self._linear_jerk, self._ocp_dt
        )

        q_list = [q0]
        T_list = [T0]
        q = q0.copy()
        self.max_line_error = 0.0
        for si in s[1:]:
            T = interpolate_se3(T0, T_final, float(si))
            q = self._ik.solve(T, q, q_ref=(1.0 - si) * q0 + si * q1)
            self.max_line_error = max(
                self.max_line_error,
                float(np.linalg.norm(self._ik.fk(q).translation - T.translation)),
            )
            q_list.append(q)
            T_list.append(T)
        q_arr = np.array(q_list)

        dq_arr = np.zeros_like(q_arr)
        if len(q_arr) > 1:
            dq_arr[:-1] = np.diff(q_arr, axis=0) / self._ocp_dt  # rest at the end

        return [
            TrajectoryPoint(
                id=i,
                time_ns=0,
                robot_configuration=q_arr[i],
                robot_velocity=dq_arr[i],
                robot_acceleration=np.zeros(self._nv),
                robot_effort=np.zeros(self._nv),
                forces={self._measurement_frame_id: pin.Force.Zero()},
                end_effector_poses={self._tool_frame_id_name: T_list[i]},
            )
            for i in range(len(q_arr))
        ]
