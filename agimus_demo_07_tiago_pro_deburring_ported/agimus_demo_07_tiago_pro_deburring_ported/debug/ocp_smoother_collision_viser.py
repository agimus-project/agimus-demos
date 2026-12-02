"""Viser window showing the planner scene as seen by the OCP smoother.

The model is the one of the smoother's `TrajecotryOptimizer` (robot and
environment descriptions with collision capsules, moving joints of the planner,
other joints locked at neutral, `self_collision: false`). Its collision pairs
are the ones the smoother adds as constraints: every
`ocp_smoother.robot_collision_links` against every
`ocp_smoother.environment_links`, with a lower bound of
`ocp_smoother.collision_distance`.

The window shows, for the last planned motion:

- the HPP path sampled at the MPC time step (what the smoother receives),
- the OCP input: the HPP path resampled to the OCP nodes (the warm start and
  the configuration reference),
- the OCP output: the optimized nodes.

When the smoother is disabled (`smooth_with_ocp:=false`) the same model is
built and only the HPP path is shown, to check it against the capsules the
smoother would use.
"""

from __future__ import annotations

import itertools

import numpy as np
import numpy.typing as npt
import pinocchio as pin
from agimus_controller.factory.robot_model import RobotModelParameters, RobotModels

from agimus_controller.viewer.collision_viser import CollisionViser

HPP_LABEL = "HPP path (sampled)"
OCP_INPUT_LABEL = "OCP input nodes"
OCP_OUTPUT_LABEL = "OCP output nodes"


def smoother_robot_models(
    robot_description: str, environment_description: str, moving_joints: list[str]
) -> RobotModels:
    """Same models as `TrajecotryOptimizer` builds for the smoother."""
    return RobotModels(
        RobotModelParameters(
            robot_urdf=robot_description,
            env_urdf=environment_description,
            moving_joint_names=moving_joints,
            free_flyer=False,
            collision_as_capsule=True,
            self_collision=False,
            armature=np.ones(len(moving_joints)) * 0.1,
        )
    )


class OCPSmootherCollisionViser:
    def __init__(
        self,
        robot_models: RobotModels,
        robot_collision_links: list[str],
        environment_links: list[str],
        collision_distance: float,
        locked_joints: dict[str, float],
        smoother_enabled: bool,
        optimizer_ocp_dt: float,
        port: int = 8082,
        logger=None,
        extra_collision_pairs: list[tuple[str, str]] = (),
    ) -> None:
        self._optimizer_ocp_dt = optimizer_ocp_dt
        self._pending_ocp: dict | None = None

        # Same order as OCPSmoother._generate_ocp_config(): constraint
        # `collision_{i}` is the i-th pair of the product.
        pairs = list(itertools.product(robot_collision_links, environment_links))
        pair_info = {
            pair: f"constraint `collision_{i}`, d ≥ {collision_distance * 1e3:.1f} mm"
            for i, pair in enumerate(pairs)
        }
        # TiagoOCPSmoother: `extra_collision_pairs` as `self_collision_{i}`.
        for i, pair in enumerate(extra_collision_pairs):
            pair = tuple(pair)
            pairs.append(pair)
            pair_info[pair] = (
                f"constraint `self_collision_{i}`, d ≥ {collision_distance * 1e3:.1f} mm"
            )

        model = robot_models.robot_model
        full = robot_models.full_robot_model
        neutral = pin.neutral(full)
        problems = []
        for name, value in locked_joints.items():
            if not full.existJointName(name):
                problems.append(f"Locked joint `{name}` is not in the smoother model.")
                continue
            joint = full.joints[full.getJointId(name)]
            if joint.nq == 1 and abs(neutral[joint.idx_q] - value) > 1e-3:
                problems.append(
                    f"`{name}` is locked at {neutral[joint.idx_q]:.3f} (neutral) in the "
                    f"smoother model, at {value:.3f} in HPP (`locked_joints`)."
                )
        if not smoother_enabled:
            problems.append(
                "The OCP smoother is disabled (`smooth_with_ocp:=false`): only the HPP "
                "path is shown, in the model the smoother would use."
            )

        description = (
            "Model of the OCP smoother of `deburring_path_planner_node`: moving joints "
            f"{', '.join(f'`{model.names[j]}`' for j in range(1, model.njoints))}, "
            "other joints locked at neutral, capsules, no self collision.\n\n"
            "Pairs: `ocp_smoother.robot_collision_links` × "
            "`ocp_smoother.environment_links`, plus `ocp_smoother.extra_collision_pairs`, "
            "constrained on every node."
        )
        self._viewer = CollisionViser(
            title="OCP smoother collision model",
            model=model,
            collision_model=robot_models.collision_model,
            visual_model=robot_models.visual_model,
            pairs=pairs,
            pair_info=pair_info,
            description=description,
            warning_distance=collision_distance,
            port=port,
            logger=logger,
        )
        missing = self._viewer.missing_pairs
        if missing:
            problems.append(
                f"{len(missing)} smoother pairs use geometries missing from the model: "
                "the smoother fails to build its OCP."
            )
        self._viewer.set_problems(problems)

    def on_ocp_solved(
        self, q_input: npt.ArrayLike, q_output: npt.ArrayLike, kkt_norm: float
    ) -> None:
        """Called by the optimizer of the smoother after each solve."""
        self._pending_ocp = {
            OCP_INPUT_LABEL: np.asarray(q_input),
            OCP_OUTPUT_LABEL: np.asarray(q_output),
            "kkt": kkt_norm,
        }

    def on_path(self, q_hpp: npt.ArrayLike, label: str) -> None:
        """Called by the HPP generator once a path is sampled and smoothed."""
        ocp, self._pending_ocp = self._pending_ocp, None
        trajectories = {HPP_LABEL: np.asarray(q_hpp)}
        text = f"**{label}**: HPP path of {len(q_hpp)} points."
        if ocp is not None:
            trajectories[OCP_INPUT_LABEL] = ocp[OCP_INPUT_LABEL]
            trajectories[OCP_OUTPUT_LABEL] = ocp[OCP_OUTPUT_LABEL]
            n = len(ocp[OCP_OUTPUT_LABEL])
            text += (
                f" OCP: {n} nodes, dt {self._optimizer_ocp_dt} s, "
                f"KKT norm {ocp['kkt']:.2e}."
            )
        self._viewer.set_trajectories(trajectories, text)
