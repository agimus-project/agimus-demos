import contextlib
import copy

import numpy as np
import numpy.typing as npt
import pinocchio as pin
import yaml

import agimus_demo_07_deburring.planner.trajecory_smoothers.ocp_smoother as panda_ocp_smoother
from agimus_demo_07_deburring.planner.ocp.trajectory_optimizer import (
    TrajecotryOptimizer,
)
from agimus_demo_07_deburring.planner.trajecory_smoothers.ocp_smoother import (
    OCPSmoother,
)


def resample(trajectory: npt.ArrayLike, n_samples: int) -> npt.ArrayLike:
    """Linearly resamples a joint trajectory to `n_samples` points, keeping
    both ends."""
    trajectory = np.asarray(trajectory)
    old_times = np.linspace(0.0, 1.0, trajectory.shape[0])
    new_times = np.linspace(0.0, 1.0, n_samples)
    return np.column_stack(
        [
            np.interp(new_times, old_times, trajectory[:, i])
            for i in range(trajectory.shape[1])
        ]
    )


class TiagoTrajectoryOptimizer(TrajecotryOptimizer):
    """`TrajecotryOptimizer` with the number of joints taken from the model
    instead of the hard-coded 7 of the Panda.

    The trajectory is always resampled to the nodes of the OCP, so that the
    whole trajectory is optimized and its last point is the terminal node.
    """

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        # Called after each solve with (input nodes, output nodes, KKT norm),
        # used by the debug viewer.
        self.solve_callback = None
        for wpt in (self._running_wpt, self._terminal_wpt):
            wpt.weights.w_robot_acceleration = np.zeros(self._nv)

    def __call__(
        self, trajectory: npt.ArrayLike, T_final: pin.SE3
    ) -> tuple[npt.ArrayLike, float] | tuple[None, None]:
        trajectory = resample(trajectory, self._horizon + 1)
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
            T_ee = (
                T_final
                if is_terminal
                else self._robot_data.oMf[self._ee_tool_frame_pin]
            )
            p.point.end_effector_poses[self._ee_tool_frame] = T_ee
            return p

        self._ocp.set_reference_weighted_trajectory(
            [
                _create_trajectory_point(q, i == self._horizon)
                for i, q in enumerate(trajectory)
            ]
        )
        # Constraint names come from OCPSmoother._generate_ocp_config().
        constraints = (
            self._ocp.problem.terminalModel.differential.constraints.constraints
        )
        constraints["ee_placement"].constraint.residual.reference = T_final.translation
        constraints["ee_rotation"].constraint.residual.reference = T_final.rotation

        self._ocp.solve(x0, x_init, u_init)
        result = np.array([x[: self._nq] for x in self._ocp.ocp_results.states])
        kkt_norm = self._ocp._debug_data.kkt_norm
        if self.solve_callback is not None:
            try:
                self.solve_callback(trajectory, result, kkt_norm)
            except Exception as e:
                print(f"OCP smoother solve callback failed: {e}", flush=True)
        return result, kkt_norm


@contextlib.contextmanager
def _use_optimizer(optimizer_class):
    """OCPSmoother instantiates the optimizer class of its own module, swap it
    while the smoother is constructed."""
    original = panda_ocp_smoother.TrajecotryOptimizer
    panda_ocp_smoother.TrajecotryOptimizer = optimizer_class
    try:
        yield
    finally:
        panda_ocp_smoother.TrajecotryOptimizer = original


def parse_collision_pairs(entries: list[str]) -> list[tuple[str, str]]:
    """Pairs given as "first, second" strings, empty entries ignored."""
    pairs = []
    for entry in entries:
        if not entry.strip():
            continue
        names = [n.strip() for n in entry.split(",")]
        if len(names) != 2 or not all(names):
            raise ValueError(f"Collision pair '{entry}' is not 'first, second'.")
        pairs.append((names[0], names[1]))
    return pairs


class TiagoOCPSmoother(OCPSmoother):
    """`OCPSmoother` with collision pairs added to the dense
    `robot_collision_links` × `environment_links` matrix (e.g. self collision
    between two robot geometries).

    The extra pairs are constrained on every node like the others, as
    `self_collision_{i}` (after `collision_{i}` of the matrix).
    """

    def __init__(
        self, *, extra_collision_pairs: list[tuple[str, str]] = (), **kwargs
    ) -> None:
        self._extra_collision_pairs = list(extra_collision_pairs)
        super().__init__(**kwargs)

    def _generate_ocp_config(
        self,
        robot_model,
        running_costs,
        terminal_costs,
        robot_collision_links,
        environment_links,
        collision_distance,
        joint_shrink_range,
    ):
        path = super()._generate_ocp_config(
            robot_model,
            running_costs,
            terminal_costs,
            robot_collision_links,
            environment_links,
            collision_distance,
            joint_shrink_range,
        )
        if not self._extra_collision_pairs:
            return path
        with open(path) as f:
            data = yaml.safe_load(f)
        extra = [
            self._create_constraint(
                f"self_collision_{i}",
                collision_distance,
                "inf",
                {"class": "ResidualDistanceCollision", "collision_pair": [a, b]},
            )
            for i, (a, b) in enumerate(self._extra_collision_pairs)
        ]
        for model in ("running_model", "terminal_model"):
            data[model]["differential"]["constraints"].extend(copy.deepcopy(extra))
        with open(path, "w") as f:
            yaml.Dumper.ignore_aliases = lambda *args: True
            yaml.dump(data, f, sort_keys=False)
        return path


def create_ocp_smoother(**kwargs) -> OCPSmoother:
    """`TiagoOCPSmoother` using `TiagoTrajectoryOptimizer`, takes the arguments
    of `OCPSmoother` and `extra_collision_pairs`."""
    with _use_optimizer(TiagoTrajectoryOptimizer):
        return TiagoOCPSmoother(**kwargs)
