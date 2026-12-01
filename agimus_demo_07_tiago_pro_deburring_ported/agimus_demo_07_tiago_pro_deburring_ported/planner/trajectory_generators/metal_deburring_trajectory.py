"""Metal deburring force profile for TIAGo Pro.

Port of agimus_demo_07_deburring's MetalDeburringPathGenerator. On TIAGo the
tool is a separate spindle (commanded on its own topic by the planner node),
so the arm stays stationary at the grasp configuration and only the force
reference changes (as in the fixed TIAGo demo `_append_metal_deburring`):

    positioning : 0 -> positioning_force over positioning_time
    deburring   : positioning_force -> deburring_force at force_rate_up, hold,
                  -> positioning_force at force_rate_down, within deburring_time
    unload      : positioning_force -> 0 at force_rate_down

The force reference is expressed in the world frame as in the Panda demo:
a push of `f` along the tool axis is `R_final * [0, 0, -f]`.
"""

from math import ceil

import numpy as np
import pinocchio as pin
from agimus_controller.trajectory import TrajectoryPoint

from agimus_demo_07_deburring.planner.trajectory_generators.trajectory_generator import (
    GenericTrajectoryGenerator,
)


class TiagoMetalDeburringPathGenerator(GenericTrajectoryGenerator):
    def __init__(
        self,
        robot_model: pin.Model,
        ocp_dt: float,
        positioning_time: float,
        positioning_force: float,
        deburring_time: float,
        deburring_force: float,
        force_rate_up: float,
        force_rate_down: float,
        tool_frame_id: str,
        measurement_frame_id: str,
    ) -> None:
        if deburring_force < positioning_force:
            raise ValueError("deburring_force must be >= positioning_force")
        self._nv = robot_model.nv
        self._ocp_dt = ocp_dt
        self._positioning_time = positioning_time
        self._positioning_force = positioning_force
        self._deburring_time = deburring_time
        self._deburring_force = deburring_force
        self._force_rate_up = force_rate_up
        self._force_rate_down = force_rate_down
        self._tool_frame_id_name = tool_frame_id
        self._measurement_frame_id = measurement_frame_id
        # Raise at construction if ramps do not fit in their segments.
        self.compute_force_profile()

    def _force_ramp(self, f_start, f_target, f_end, n_steps) -> np.ndarray:
        """MetalDeburringPathGenerator._compute_force_ramp(): ramp f_start ->
        f_target at force_rate_up, hold, ramp toward f_end at force_rate_down,
        in exactly n_steps samples."""
        dt = self._ocp_dt
        n_up = ceil((f_target - f_start) / self._force_rate_up / dt)
        n_down = abs(ceil((f_end - f_target) / self._force_rate_down / dt))
        n_hold = n_steps - (n_up + n_down)
        if n_hold < 0:
            raise ValueError(
                f"Force ramping time is too long ({(n_up + n_down) * dt:.2f}s for a "
                f"{n_steps * dt:.2f}s segment). Increase the rate of change of force "
                "or lengthen positioning_time / deburring_time."
            )
        up = f_start + self._force_rate_up * np.arange(n_up) * dt
        hold = np.full(n_hold, float(f_target))
        down = f_target - self._force_rate_down * np.arange(n_down) * dt
        return np.concatenate([up, hold, down])

    def compute_force_profile(self) -> np.ndarray:
        dt = self._ocp_dt
        f_pos, f_deb = self._positioning_force, self._deburring_force
        n_pos = ceil(self._positioning_time / dt)
        n_deb = ceil(self._deburring_time / dt)
        n_unload = ceil(f_pos / self._force_rate_down / dt)
        return np.concatenate(
            [
                self._force_ramp(0.0, f_pos, f_pos, n_pos),
                self._force_ramp(f_pos, f_deb, f_pos, n_deb),
                f_pos - self._force_rate_down * np.arange(n_unload) * dt,
                [0.0],
            ]
        )

    def get_path(
        self,
        q0,
        T_final: pin.SE3,
        handle_name: str | None = None,
        T_init: pin.SE3 | None = None,
    ) -> list[TrajectoryPoint]:
        q0 = np.asarray(q0, dtype=float)
        # World aligned force: rotate only, the force is applied at the contact
        # point of the measurement frame (LOCAL_WORLD_ALIGNED in the OCP).
        R_final = pin.SE3(T_final.rotation, np.zeros(3))

        def _point(i: int, force: float) -> TrajectoryPoint:
            f = pin.Force.Zero()
            f.linear[2] = -force
            return TrajectoryPoint(
                id=i,
                time_ns=0,
                robot_configuration=q0,
                robot_velocity=np.zeros(self._nv),
                robot_acceleration=np.zeros(self._nv),
                robot_effort=np.zeros(self._nv),
                forces={self._measurement_frame_id: R_final.act(f)},
                end_effector_poses={self._tool_frame_id_name: T_final},
            )

        return [_point(i, f) for i, f in enumerate(self.compute_force_profile())]
