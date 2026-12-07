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
        """Joint configuration expected at `T_final`, e.g. the grasp found by
        HPP. If None, IK of `T_final` from the start configuration is used."""
        self._q_end = None if q_end is None else np.asarray(q_end, dtype=float)

    def get_path(
        self,
        q0,
        T_final: pin.SE3,
        handle_name: str | None = None,
        T_init: pin.SE3 | None = None,
    ) -> list[TrajectoryPoint]:
        """Straight line of the tool frame from `T_init` to `T_final` with an
        S-curve speed profile, starting and ending at rest.

        Each joint reference is the IK of the line pose, pulled toward the
        joint interpolation between `q0` and the end configuration.
        """
        q0 = np.asarray(q0, dtype=float)
        T0 = self._ik.fk(q0) if T_init is None else T_init
        q_end = self._q_end if self._q_end is not None else self._ik.solve(T_final, q0)

        dist = float(np.linalg.norm(T_final.translation - T0.translation))
        progress = s_curve_profile(
            dist, self._linear_vel, self._linear_acc, self._linear_jerk, self._ocp_dt
        )

        configurations = [q0]
        poses = [T0]
        q = q0.copy()
        self.max_line_error = 0.0
        for s in progress[1:]:
            T = interpolate_se3(T0, T_final, float(s))
            q = self._ik.solve(T, q, q_ref=(1.0 - s) * q0 + s * q_end)
            line_error = float(
                np.linalg.norm(self._ik.fk(q).translation - T.translation)
            )
            self.max_line_error = max(self.max_line_error, line_error)
            configurations.append(q)
            poses.append(T)
        configurations = np.array(configurations)

        # Last velocity stays zero: the motion ends at rest.
        velocities = np.zeros_like(configurations)
        velocities[:-1] = np.diff(configurations, axis=0) / self._ocp_dt

        return [
            TrajectoryPoint(
                id=i,
                time_ns=0,
                robot_configuration=configurations[i],
                robot_velocity=velocities[i],
                robot_acceleration=np.zeros(self._nv),
                robot_effort=np.zeros(self._nv),
                forces={self._measurement_frame_id: pin.Force.Zero()},
                end_effector_poses={self._tool_frame_id_name: poses[i]},
            )
            for i in range(len(configurations))
        ]
