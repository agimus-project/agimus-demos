from math import ceil

import numpy as np
import pinocchio as pin
from agimus_controller.trajectory import TrajectoryPoint

from agimus_demo_07_deburring.planner.trajectory_generators.trajectory_generator import (
    GenericTrajectoryGenerator,
)


def _smooth_ramp(n_steps: int) -> np.ndarray:
    """`n_steps` samples of a quintic 0 -> 1 ramp (zero velocity and
    acceleration at both ends), stopping one step before 1 like `_ramp`."""
    t = np.arange(n_steps) / max(n_steps, 1)
    return t**3 * (10.0 - 15.0 * t + 6.0 * t**2)


def _ramp(start: float, end: float, n_steps: int) -> np.ndarray:
    """`n_steps` samples from `start` toward `end`, stopping one step before
    `end`, which is the first sample of the next phase."""
    return start + (end - start) * np.arange(n_steps) / max(n_steps, 1)


class TiagoMetalDeburringPathGenerator(GenericTrajectoryGenerator):
    def __init__(
        self,
        robot_model: pin.Model,
        ocp_dt: float,
        force_gain_ramp_time: float,
        position_gain_ramp_time: float,
        contact_force: float,
        deburring_time: float,
        deburring_force: float,
        force_rate_up: float,
        force_rate_down: float,
        release_hold_time: float,
        release_backoff_time: float,
        settle_time: float,
        tool_frame_id: str,
        measurement_frame_id: str,
    ) -> None:
        if deburring_force < contact_force:
            raise ValueError("deburring_force must be >= contact_force")
        self._nv = robot_model.nv
        self._ocp_dt = ocp_dt
        self._force_gain_ramp_time = force_gain_ramp_time
        self._position_gain_ramp_time = position_gain_ramp_time
        self._contact_force = contact_force
        self._deburring_time = deburring_time
        self._deburring_force = deburring_force
        self._force_rate_up = force_rate_up
        self._force_rate_down = force_rate_down
        self._release_hold_time = release_hold_time
        self._release_backoff_time = release_backoff_time
        self._settle_time = settle_time
        self._tool_frame_id_name = tool_frame_id
        self._measurement_frame_id = measurement_frame_id

    def compute_profile(
        self,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Force magnitude [N] along the tool axis, scale [0, 1] of the force
        weight (`weights.deburring_motion.w_desired_force`), scale [0, 1] of
        the tool position weight (`weights.deburring_motion.w_frame_translation`)
        and release backoff, one sample per `ocp_dt`.

        Engaging, the force tracking takes over before the position tracking is
        released. Releasing, the force is unloaded, then the position tracking
        takes over again at the measured tool pose (no motion requested), then
        the contact model is switched off, and only then the tool is moved back
        in free space, slowly:

         1. preload:       force 0 -> contact_force at force_rate_up,
                           force gain 0, position gain 1
         2. force gain up: force contact_force, force gain 0 -> 1 over
                           force_gain_ramp_time, position gain 1
         3. position down: force contact_force, force gain 1, position gain
                           1 -> 0 over position_gain_ramp_time
         4. force up:      contact_force -> deburring_force at force_rate_up,
                           force gain 1, position gain 0
         5. hold:          deburring_force for deburring_time
         6. force down:    deburring_force -> 0 at force_rate_down, force gain 1,
                           position gain 0
         7. release:       force 0 for release_hold_time, force gain 1,
                           position gain 0
         8. position up:   force 0, force gain 1, position gain 0 -> 1 over
                           position_gain_ramp_time, tool position reference at
                           the measured tool pose (backoff 0)
         9. contact off:   force 0, force gain 1 -> 0 over force_gain_ramp_time,
                           position gain 1, backoff 0
        10. backoff:       force gain 0, position gain 1, backoff 0 -> 1 (quintic)
                           over release_backoff_time
        11. settle:        force gain 0, position gain 1, backoff 1 for
                           settle_time, before switching to the retraction

        The backoff is the fraction of `release_backoff_distance` the tool
        position reference is moved back from the measured tool pose along the
        tool axis (applied by the planner when publishing, see
        DeburringPathPlanner), NaN before the position up (planned reference).

        The small `contact_force` keeps the MPC pushing the tool toward the hole
        while the force weight ramps up. The force stays at 0 from the end of the
        force down.
        """
        dt = self._ocp_dt
        f, f_c = self._deburring_force, self._contact_force
        rate_up, rate_down = self._force_rate_up, self._force_rate_down
        # ceil, so that no step exceeds the requested rate.
        n_preload = ceil(f_c / rate_up / dt)
        n_gain = ceil(self._force_gain_ramp_time / dt)
        n_pos = ceil(self._position_gain_ramp_time / dt)
        n_up = ceil((f - f_c) / rate_up / dt)
        n_hold = ceil(self._deburring_time / dt)
        n_down = ceil(f / rate_down / dt)
        n_release = ceil(self._release_hold_time / dt)
        n_backoff = ceil(self._release_backoff_time / dt)
        # At least one sample, ending the profile with zero force and gain.
        n_settle = max(1, ceil(self._settle_time / dt))
        n_engaged = n_preload + n_gain + n_pos + n_up + n_hold + n_down + n_release
        force = np.concatenate(
            [
                _ramp(0.0, f_c, n_preload),
                np.full(n_gain + n_pos, float(f_c)),
                _ramp(f_c, f, n_up),
                np.full(n_hold, float(f)),
                _ramp(f, 0.0, n_down),
                np.zeros(n_release + n_pos + n_gain + n_backoff + n_settle),
            ]
        )
        force_gain = np.concatenate(
            [
                np.zeros(n_preload),
                _ramp(0.0, 1.0, n_gain),
                np.ones(n_pos + n_up + n_hold + n_down + n_release + n_pos),
                _ramp(1.0, 0.0, n_gain),
                np.zeros(n_backoff + n_settle),
            ]
        )
        position_gain = np.concatenate(
            [
                np.ones(n_preload + n_gain),
                _ramp(1.0, 0.0, n_pos),
                np.zeros(n_up + n_hold + n_down + n_release),
                _ramp(0.0, 1.0, n_pos),
                np.ones(n_gain + n_backoff + n_settle),
            ]
        )
        backoff = np.concatenate(
            [
                np.full(n_engaged, np.nan),
                np.zeros(n_pos + n_gain),
                _smooth_ramp(n_backoff),
                np.ones(n_settle),
            ]
        )
        return force, force_gain, position_gain, backoff

    def compute_force_profile(self) -> np.ndarray:
        """Force magnitude [N] along the tool axis, see `compute_profile`."""
        return self.compute_profile()[0]

    def compute_force_weight_scales(self) -> np.ndarray:
        """Scale of the force weight of every point of `get_path`, see
        `compute_profile`."""
        return self.compute_profile()[1]

    def compute_position_weight_scales(self) -> np.ndarray:
        """Scale of the tool position weight of every point of `get_path`, see
        `compute_profile`."""
        return self.compute_profile()[2]

    def compute_release_backoffs(self) -> np.ndarray:
        """Release backoff of every point of `get_path` (NaN if none), see
        `compute_profile`."""
        return self.compute_profile()[3]

    def get_path(
        self,
        q0,
        T_final: pin.SE3,
        handle_name: str | None = None,
        T_init: pin.SE3 | None = None,
    ) -> list[TrajectoryPoint]:
        """Robot held at `q0` while the tool pushes along its z axis.

        The force reference is world aligned (LOCAL_WORLD_ALIGNED in the OCP),
        so the push is only rotated by the tool orientation.
        """
        q0 = np.asarray(q0, dtype=float)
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
