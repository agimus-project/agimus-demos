"""OCP smoother for the TIAGo arm (any number of moving joints).

agimus_demo_07_deburring's `TrajecotryOptimizer` hard-codes 7 joints
(`np.zeros(7)` for the initial velocity and the acceleration weights). With
the tool joint locked, the TIAGo arm has 6 moving joints, so this module
subclasses it with the joint count taken from the model, and builds the
unchanged Panda `OCPSmoother` on top of it.
"""

import contextlib
import copy

import numpy as np
import numpy.typing as npt
import pinocchio as pin

import agimus_demo_07_deburring.planner.trajecory_smoothers.ocp_smoother as panda_ocp_smoother
from agimus_demo_07_deburring.planner.ocp.trajectory_optimizer import (
    TrajecotryOptimizer,
)
from agimus_demo_07_deburring.planner.trajecory_smoothers.ocp_smoother import (
    OCPSmoother,
)


class TiagoTrajectoryOptimizer(TrajecotryOptimizer):
    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        for wpt in (self._running_wpt, self._terminal_wpt):
            wpt.weights.w_robot_acceleration = np.zeros(self._nv)

    def __call__(
        self, trajectory: npt.ArrayLike, T_final: pin.SE3
    ) -> tuple[npt.ArrayLike, float] | tuple[None, None]:
        # Same as the Panda version, with the number of joints of the model.
        dq0 = np.zeros(self._nv)
        x0 = np.hstack((trajectory[0], dq0))
        velocities = np.gradient(trajectory, axis=0) / self._ocp_dt
        x_init = [np.hstack((q, dq)) for q, dq in zip(trajectory, velocities)]
        # Gravity torque for a better warm start
        u_init = [
            pin.rnea(self._robot_model, self._robot_data, q, dq0, dq0)
            for q in trajectory[:-1]
        ]

        def _create_trajectory_point(q, is_terminal):
            p = copy.deepcopy(self._terminal_wpt if is_terminal else self._running_wpt)
            p.point.robot_configuration = q
            pin.framesForwardKinematics(self._robot_model, self._robot_data, q)
            T_ee = T_final if is_terminal else self._robot_data.oMf[self._ee_tool_frame_pin]
            p.point.end_effector_poses[self._ee_tool_frame] = T_ee
            return p

        self._ocp.set_reference_weighted_trajectory(
            [
                _create_trajectory_point(q, i == (self._horizon - 1))
                for i, q in enumerate(trajectory)
            ]
        )
        # Terminal constraints named in OCPSmoother._generate_ocp_config()
        constraints = self._ocp.problem.terminalModel.differential.constraints.constraints
        constraints["ee_placement"].constraint.residual.reference = T_final.translation
        constraints["ee_rotation"].constraint.residual.reference = T_final.rotation

        self._ocp.solve(x0, x_init, u_init)
        trajectory = np.array([x[: self._nq] for x in self._ocp.ocp_results.states])
        return trajectory, self._ocp._debug_data.kkt_norm


@contextlib.contextmanager
def _use_optimizer(optimizer_class):
    """OCPSmoother instantiates the optimizer class of its module: swap it for
    the duration of the construction."""
    original = panda_ocp_smoother.TrajecotryOptimizer
    panda_ocp_smoother.TrajecotryOptimizer = optimizer_class
    try:
        yield
    finally:
        panda_ocp_smoother.TrajecotryOptimizer = original


def create_ocp_smoother(**kwargs) -> OCPSmoother:
    """Panda `OCPSmoother` using `TiagoTrajectoryOptimizer`. Takes the
    arguments of `OCPSmoother`."""
    with _use_optimizer(TiagoTrajectoryOptimizer):
        return OCPSmoother(**kwargs)
