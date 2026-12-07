import copy

import numpy as np
import pinocchio as pin


def s_curve_profile(
    dist: float, v_max: float, a_max: float, j_max: float, dt: float
) -> np.ndarray:
    """Progress s(t) in [0, 1] of a jerk limited (7 phase) S-curve move of
    length `dist`, sampled every `dt`.

    If `dist` is too short to reach `v_max`, the peak velocity is lowered so
    that the move still ends at rest, which matters for ~cm insertions.

    Returns:
        np.ndarray: s with s[0] = 0, s[-1] = 1 and zero velocity at both ends,
            [1.0] for a zero length move.
    """
    if dist < 1e-6:
        return np.array([1.0])

    def accel_phase(v):
        # Triangular acceleration profile if a_max can not be reached.
        a = min(a_max, np.sqrt(v * j_max))
        tj = a / j_max
        ta = v / a + tj
        # Symmetric phase: covered distance is v * ta / 2.
        return a, tj, ta, v * ta / 2.0

    v = v_max
    if 2.0 * accel_phase(v)[3] > dist:
        # v_max is not reachable: bisect the peak velocity.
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
        # Deceleration mirrors the acceleration phase.
        td = t - (ta + tc)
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
    # Normalization only removes the integration drift.
    s = np.clip(s / s[-1], 0.0, 1.0)
    return np.maximum.accumulate(s)


def interpolate_se3(T_start: pin.SE3, T_end: pin.SE3, alpha: float) -> pin.SE3:
    """Linear interpolation of the translation, slerp of the rotation."""
    rot_vec = pin.log3(T_start.rotation.T @ T_end.rotation)
    return pin.SE3(
        T_start.rotation @ pin.exp3(rot_vec * alpha),
        (1.0 - alpha) * T_start.translation + alpha * T_end.translation,
    )


def align_rotation_around_z(T_target: pin.SE3, R_reference: np.ndarray) -> pin.SE3:
    """Rotate `T_target` around its own z axis so that its x axis is as close
    as possible to the one of `R_reference`.

    The tool is axisymmetric: keeps the rotation of the reference around
    the tool axis, which avoids spinning the tool joint."""
    R_rel = T_target.rotation.T @ R_reference
    theta = np.arctan2(R_rel[1, 0], R_rel[0, 0])
    R_z = pin.rpy.rpyToMatrix(np.array([0.0, 0.0, theta]))
    return pin.SE3(T_target.rotation @ R_z, T_target.translation.copy())


class ArmIK:
    """Damped least-squares IK of the tool frame on the reduced model of the
    moving joints. `locked_joint_index` is a velocity index excluded from the
    IK, if any."""

    MAX_TRANSLATION_RESIDUAL = 5e-4  # [m]
    MAX_ROTATION_RESIDUAL = 5e-3  # [rad]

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
        """Solve IK from `q_seed`, pulling toward `q_ref` in the null space of
        the tool task if given."""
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
        if not np.all(np.isfinite(q)):
            raise RuntimeError("IK returned non finite joint positions.")
        pin.framesForwardKinematics(self._model, self._data, q)
        err = pin.log6(self._data.oMf[self._frame].actInv(T_target)).vector
        if (
            np.linalg.norm(err[:3]) > self.MAX_TRANSLATION_RESIDUAL
            or np.linalg.norm(err[3:]) > self.MAX_ROTATION_RESIDUAL
        ):
            raise RuntimeError(
                f"IK did not converge: residual {1e3 * np.linalg.norm(err[:3]):.2f} mm, "
                f"{1e3 * np.linalg.norm(err[3:]):.2f} mrad (target unreachable or "
                "at a joint limit)."
            )
        return q


def build_reduced_model(
    urdf_xml: str, moving_joints: list[str], locked_joints: dict[str, float]
) -> pin.Model:
    """Reduce a whole body model to `moving_joints`, kept in this order.

    Other joints are locked at their `locked_joints` value, else at neutral,
    as in HPP."""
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
    """Tool poses at grasp and pregrasp of a handle.

    The handle frame (SRDF, in the object frame) is composed with
    `handle_to_tool`. The pregrasp is `clearance` back along the handle x axis.
    The rotation around the tool axis is aligned with `R_reference`.

    Returns:
        (T_grasp, T_pregrasp) in the world frame.
    """
    T_grasp = align_rotation_around_z(
        T_object * handle_pose * handle_to_tool, R_reference
    )
    offset = handle_to_tool.rotation.T @ np.array([-clearance, 0.0, 0.0])
    return T_grasp, T_grasp * pin.SE3(np.eye(3), offset)


def limit_depth(pose: pin.SE3, limit_point: np.ndarray, axis: np.ndarray) -> pin.SE3:
    """Returns `pose` with its translation moved back along `axis` so that it
    is not deeper than `limit_point`, depth being measured along `axis`
    (unit vector, pointing into the part). The rotation is kept. Returns
    `pose` itself when it is already not deeper than the limit.
    """
    depth = float(np.dot(pose.translation - limit_point, axis))
    if depth <= 0.0:
        return pose
    return pin.SE3(pose.rotation, pose.translation - depth * np.asarray(axis))
