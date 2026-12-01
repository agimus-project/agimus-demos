"""Helpers shared by the TIAGo trajectory generators.

`s_curve_profile` and `ArmIK` are reused from
agimus_demo_07_fixed_tiago_pro_deburring/hpp/orchestrator.py
(`_s_curve_profile`, `_ik_ee`, `_ik_ee_ref`), adapted to the reduced pinocchio
model of the moving joints and to a locked tool joint.
"""

import copy

import numpy as np
import pinocchio as pin


def s_curve_profile(
    dist: float, v_max: float, a_max: float, j_max: float, dt: float
) -> np.ndarray:
    """Jerk-limited (7-phase) S-curve progress s(t) in [0, 1] sampled every
    dt, for a move of length `dist` — same profile family as the Panda
    demo's SCurveGenerator, with two fixes that matter for ~cm insertions:

    * Short moves: if `dist` is too short to reach v_max, the peak velocity is
      lowered so the profile still ends AT REST (SCurveGenerator keeps v_max
      with a negative cruise time).
    * Acceleration-phase distance is v * t_acc / 2 (the phase is symmetric),
      so the raw profile ends at `dist` without renormalisation.

    Returns s with s[0] = 0, s[-1] = 1, ds = 0 at both ends; a single [1.0]
    for a ~zero move."""
    if dist < 1e-6:
        return np.array([1.0])

    def accel_phase(v):
        a = min(a_max, np.sqrt(v * j_max))  # triangular accel if a_max unreachable
        tj = a / j_max
        ta = v / a + tj
        return a, tj, ta, v * ta / 2.0

    v = v_max
    if 2.0 * accel_phase(v)[3] > dist:  # can't reach v_max: bisect the peak
        lo, hi = 0.0, v_max
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if 2.0 * accel_phase(mid)[3] <= dist else (lo, mid)
        v = lo
    a, tj, ta, d_acc = accel_phase(v)
    tc = max(0.0, (dist - 2.0 * d_acc) / v)
    t_total = 2.0 * ta + tc

    def jerk(t):
        if t < tj:
            return j_max
        if t < ta - tj:
            return 0.0
        if t < ta:
            return -j_max
        if t < ta + tc:
            return 0.0
        td = t - (ta + tc)  # deceleration = mirrored acceleration phase
        if td < tj:
            return -j_max
        if td < ta - tj:
            return 0.0
        return j_max

    # Integrate jerk on a fine sub-grid, then sample on the dt grid.
    sub = 20
    n = max(2, int(np.ceil(t_total / dt)) + 1)
    h = t_total / ((n - 1) * sub)
    acc = vel = pos = 0.0
    s = np.zeros(n)
    for k in range((n - 1) * sub):
        acc += jerk((k + 0.5) * h) * h
        vel += acc * h
        pos += vel * h
        if (k + 1) % sub == 0:
            s[(k + 1) // sub] = pos
    s = np.clip(s / s[-1], 0.0, 1.0)  # removes O(h) integration drift only
    return np.maximum.accumulate(s)


def interpolate_se3(T_start: pin.SE3, T_end: pin.SE3, alpha: float) -> pin.SE3:
    """Translation lerp, rotation slerp (as in the Panda demo)."""
    rot_vec = pin.log3(T_start.rotation.T @ T_end.rotation)
    return pin.SE3(
        T_start.rotation @ pin.exp3(rot_vec * alpha),
        (1.0 - alpha) * T_start.translation + alpha * T_end.translation,
    )


def align_rotation_around_z(T_target: pin.SE3, R_reference: np.ndarray) -> pin.SE3:
    """Rotate `T_target` around its own z axis so that its x axis is as close
    as possible to the one of `R_reference`.

    The tool is axisymmetric and the rotation around its axis is left free in
    HPP, so the handle frame only constrains the tool axis. Aligning the
    remaining rotation with the current tool frame avoids asking the MPC to
    spin the wrist around the tool axis."""
    R_rel = T_target.rotation.T @ R_reference
    theta = np.arctan2(R_rel[1, 0], R_rel[0, 0])
    R_z = pin.rpy.rpyToMatrix(np.array([0.0, 0.0, theta]))
    return pin.SE3(T_target.rotation @ R_z, T_target.translation.copy())


class ArmIK:
    """Damped least-squares IK of the tool frame on the reduced model of the
    moving joints, with the tool joint excluded (locked)."""

    def __init__(
        self,
        robot_model: pin.Model,
        tool_frame_id: str,
        locked_joint_index: int | None,
        iterations: int = 60,
        tolerance: float = 1e-5,
    ) -> None:
        self._model = robot_model
        self._data = robot_model.createData()
        self._frame = robot_model.getFrameId(tool_frame_id)
        self._iters = iterations
        self._tol = tolerance
        self._active = np.array(
            [i for i in range(robot_model.nv) if i != locked_joint_index]
        )
        self._q_lo = robot_model.lowerPositionLimit
        self._q_hi = robot_model.upperPositionLimit

    def fk(self, q: np.ndarray) -> pin.SE3:
        pin.framesForwardKinematics(self._model, self._data, q)
        return copy.copy(self._data.oMf[self._frame])

    def solve(
        self, T_target: pin.SE3, q_seed: np.ndarray, q_ref: np.ndarray | None = None
    ) -> np.ndarray:
        """Solve IK from `q_seed`. `q_ref` (optional) is pulled in the null
        space of the tool task (only matters if the active joints are
        redundant)."""
        a = self._active
        q = np.clip(np.array(q_seed, dtype=float), self._q_lo, self._q_hi)
        for _ in range(self._iters):
            pin.framesForwardKinematics(self._model, self._data, q)
            err = pin.log6(self._data.oMf[self._frame].actInv(T_target)).vector
            J = pin.computeFrameJacobian(
                self._model, self._data, q, self._frame, pin.LOCAL
            )[:, a]
            J_pinv = J.T @ np.linalg.inv(J @ J.T + 1e-6 * np.eye(6))
            step_a = J_pinv @ err
            if q_ref is not None:
                step_a += (np.eye(len(a)) - J_pinv @ J) @ (np.asarray(q_ref)[a] - q[a])
            q[a] = np.clip(q[a] + step_a, self._q_lo[a], self._q_hi[a])
            if np.linalg.norm(err) < self._tol and np.linalg.norm(step_a) < self._tol:
                break
        return q


def build_reduced_model(
    urdf_xml: str, moving_joints: list[str], locked_joints: dict[str, float]
) -> pin.Model:
    """Reduce a whole body model to `moving_joints` (kept in this order).

    Other joints are locked at `locked_joints` values, else at neutral (the
    same values as in HPP)."""
    full_model = pin.buildModelFromXML(urdf_xml)
    q_ref = pin.neutral(full_model)
    for name, value in locked_joints.items():
        if not full_model.existJointName(name):
            raise RuntimeError(f"Locked joint '{name}' not found in the URDF.")
        joint = full_model.joints[full_model.getJointId(name)]
        if joint.nq == 2:
            q_ref[joint.idx_q : joint.idx_q + 2] = [np.cos(value), np.sin(value)]
        else:
            q_ref[joint.idx_q] = value
    missing = [j for j in moving_joints if not full_model.existJointName(j)]
    if missing:
        raise RuntimeError(f"Moving joints {missing} not found in the URDF.")
    lock_ids = [
        jid
        for jid in range(1, full_model.njoints)
        if full_model.names[jid] not in moving_joints
    ]
    model = pin.buildReducedModel(full_model, lock_ids, q_ref)
    model_order = [model.names[i] for i in range(1, model.njoints)]
    if model_order != list(moving_joints):
        raise RuntimeError(
            f"Order of moving joints in the URDF {model_order} differs from "
            f"`moving_joints` {list(moving_joints)}."
        )
    return model


def handle_targets(
    T_object: pin.SE3,
    handle_pose: pin.SE3,
    clearance: float,
    handle_to_tool: pin.SE3,
    R_reference: np.ndarray,
) -> tuple[pin.SE3, pin.SE3]:
    """Tool poses at grasp and pregrasp of a handle, generic for any hole.

    The handle frame (SRDF, in the object frame) is composed with
    `handle_to_tool` (rotation and offset). The pregrasp is `clearance` back
    along the HPP approach axis (handle x axis). The free rotation around the
    tool axis is aligned with `R_reference` (current tool rotation).

    Returns:
        (T_grasp, T_pregrasp) in the world frame.
    """
    T_grasp = align_rotation_around_z(
        T_object * handle_pose * handle_to_tool, R_reference
    )
    offset = handle_to_tool.rotation.T @ np.array([-clearance, 0.0, 0.0])
    return T_grasp, T_grasp * pin.SE3(np.eye(3), offset)
