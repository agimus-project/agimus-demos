"""Score recordings of the Agimus demos; prints one line per check.

usage: evaluate.py pd|mpc|collision|deburring RECORDING.npz
"""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import coal
import numpy as np
import pinocchio as pin
from ament_index_python.packages import get_package_share_directory as share
from scipy.signal import butter, filtfilt

JOINTS = [f"fer_joint{i}" for i in range(1, 8)]
SENSOR = "ati_mini45_measurement_reference"
TOOL = "fer_ati_mini45_with_compact_camera_tool"
# Order used by the authors' sequencer_node for "plastic"
HOLES = (
    "hole_left_41 hole_left_01 hole_left_04 hole_back_left_4 "
    "hole_back_right_2 hole_left_inside_33 hole_back_left_8"
).split()
BUFFER_DELAY = 0.2  # ocp_buffer_size (100 points) times ocp_dt (2 ms)
WORST_PAPER_RMSE = 17.41  # N, Table I


def rms(x, axis=None):
    return np.sqrt(np.mean(np.square(x), axis=axis))


class Run:
    def __init__(self, path):
        self.data = np.load(path)
        joints = self.data["joints"]
        _, first = np.unique(joints[:, 0], return_index=True)
        self.t, self.q = joints[first, 0], joints[first, 1:8]
        self.dq = joints[first, 8:15]
        clock = self.data["clock"]
        moved = clock[:, 0] > self.t[0]
        sim, wall = np.ptp(clock[moved], axis=0)
        print(
            f"  simulated {sim:.1f} s in {wall:.1f} s, real-time factor {sim / wall:.3f}"
        )

    def models(self, with_environment=False):
        """The authors' own reduced models, with capsules as in their OCP."""
        from agimus_controller.factory.robot_model import (
            RobotModelParameters,
            RobotModels,
        )

        environment = {}
        if with_environment:
            environment["env_urdf"] = str(self.data["environment_description"])
        parameters = RobotModelParameters(
            robot_urdf=str(self.data["robot_description_with_collision"]),
            moving_joint_names=JOINTS,
            free_flyer=False,
            collision_as_capsule=True,
            self_collision=False,
            armature=np.full(7, 0.1),
            **environment,
        )
        return RobotModels(parameters)

    def poses(self, model, frame, q=None):
        data, index = model.createData(), model.getFrameId(frame)
        assert index < model.nframes, frame
        rotations, positions = [], []
        for row in self.q if q is None else q:
            pin.framesForwardKinematics(model, data, row)
            rotations.append(data.oMf[index].rotation.copy())
            positions.append(data.oMf[index].translation.copy())
        return np.array(rotations), np.array(positions)


def verdict(name, ok):
    print(f"  {name}: {'PASS' if ok else 'FAIL'}")
    return bool(ok)


def pd(run):
    """Demo 02: q = q0 + A (1 - cos(2 pi t / T)), A = 0.1 rad, T = 4 s."""
    amplitude, period = 0.1, 4.0
    w = 2 * np.pi / period
    # The start time of the reference is not published: one value for all seven
    # joints is fitted (the arm sags slightly before the reference starts, so
    # the first motion does not mark it).
    lifted = np.abs(run.q[:, 0] - run.q[0, 0]) > 0.02
    guess = run.t[np.argmax(lifted)]

    def error(begin):
        inside = (run.t > begin + period) & (run.t < begin + 5 * period)
        wave = amplitude * (1 - np.cos(w * (run.t[inside] - begin)))
        # pd_plus_controller takes the first measured configuration as centre
        start = run.q[np.searchsorted(run.t, begin)]
        return run.q[inside] - start - wave[:, None]

    begin = min(guess + np.arange(-2, 2, 0.01), key=lambda s: rms(error(s)))
    window = (run.t > begin + period) & (run.t < begin + 5 * period)
    t, q = run.t[window], run.q[window]
    print(f"  reference starts at {begin:.2f} s, window {np.ptp(t):.1f} s")
    basis = np.c_[np.ones_like(t), np.cos(w * t), np.sin(w * t)]
    fit = np.linalg.lstsq(basis, q, rcond=None)[0]
    size, e = np.hypot(fit[1], fit[2]), rms(error(begin), 0)
    print("  amplitude [rad]", np.round(size, 4))
    print("  RMSE [rad]     ", np.round(e, 4))
    enough = np.ptp(t) > 3.9 * period
    ok = enough and (np.abs(size - amplitude) < 0.25 * amplitude).all()
    return verdict("C1", ok and (e <= 0.04).all())


def mpc(run):
    """Demo 03: tool against the sinusoid in the published joint reference."""
    model = run.models().robot_model
    refs = run.data["refs"]
    _, target = run.poses(model, "fer_hand_tcp", refs[:, 2:9])
    _, tool = run.poses(model, "fer_hand_tcp")
    # The node starts only when its buffer is full, so a point is used some time
    # after it was published. Points are 10 ms apart and used one by one; take
    # the single delay that fits best and report it.
    clock = refs[0, 1] + 0.01 * (refs[:, 0] - 1)
    window = (run.t > clock[0] + 8.0) & (run.t < clock[-1] - 0.5)
    t, tool = run.t[window], tool[window]

    def error(delay):
        return tool - np.c_[[np.interp(t - delay, clock, c) for c in target.T]].T

    delay = min(np.arange(0, 4, 0.01), key=lambda d: rms(error(d)))
    e = np.linalg.norm(error(delay), axis=1)
    span = np.ptp(tool, axis=0)
    print(f"  window {np.ptp(t):.1f} s, delay {delay:.2f} s")
    print("  reference peak to peak [m]", np.round(np.ptp(target, axis=0), 4))
    print("  tool peak to peak [m]     ", np.round(span, 4))
    print(f"  tool RMSE {rms(e):.4f} m, max {e.max():.4f} m")
    enough = np.ptp(t) >= 16
    ok = enough and rms(e) <= 0.02 and (np.abs(span[:2] - 0.1) < 0.025).all()
    return verdict("C2", ok)


def collision(run):
    """Demo 08: distance between the two capsules of the hard constraint."""
    models = run.models(with_environment=True)
    model, geometry = models.robot_model, models.collision_model.copy()
    hand = geometry.getGeometryId("fer_hand_sc_capsule_0")
    ball = geometry.getGeometryId("obstacle_capsule_0")
    # pose published by obstacle_pose_publisher
    geometry.geometryObjects[ball].placement = pin.XYZQUATToSE3(
        np.array([0.5, 0.0, 0.2, 1.0, 0.0, 0.0, 0.0])
    )
    geometry.removeAllCollisionPairs()
    geometry.addCollisionPair(pin.CollisionPair(hand, ball))
    for i in (hand, ball):
        g = geometry.geometryObjects[i]
        print(
            f"  {g.name}: radius {g.geometry.radius}, length {2 * g.geometry.halfLength:.3f}"
        )
    data, gdata = model.createData(), geometry.createData()
    distance = []
    for q in run.q:
        pin.updateGeometryPlacements(model, data, geometry, gdata, q)
        distance.append(pin.computeDistance(geometry, gdata, 0).min_distance)
    distance = np.array(distance)
    # Second measure: capsules as long as in the URDF. The controller builds them
    # with coal.Capsule(radius, halfLength), but the second argument is the length.
    for i, length in ((hand, 0.1), (ball, 0.1)):
        g = geometry.geometryObjects[i]
        g.geometry = coal.Capsule(g.geometry.radius, length)
    gdata, full = geometry.createData(), []
    for q in run.q:
        pin.updateGeometryPlacements(model, data, geometry, gdata, q)
        full.append(pin.computeDistance(geometry, gdata, 0).min_distance)
    print(
        f"  minimum distance with the URDF's full-length capsules {min(full) * 1e3:.1f} mm"
    )
    _, position = run.poses(model, "fer_hand")
    low = np.argmin(distance)
    print(f"  minimum distance {distance[low] * 1e3:.1f} mm at t = {run.t[low]:.2f} s")
    print(f"  time below 10 mm: {np.mean(distance < 0.01) * 100:.2f} %")
    reached = []
    for name, goal in (("left", [0.5, 0.3, 0.35]), ("right", [0.5, -0.3, 0.35])):
        gap = np.linalg.norm(position - goal, axis=1).min()
        reached.append(gap <= 0.05)
        print(f"  closest to pose_{name}: {gap * 1e3:.1f} mm")
    side = np.sign(np.where(np.abs(position[:, 1]) > 0.2, position[:, 1], 0))
    side = side[side != 0]
    print("  crossings left/right:", int(np.sum(side[1:] != side[:-1])))
    return verdict("C3", distance[low] >= 0.008 and all(reached))


def handles():
    root = ET.parse(Path(share("agimus_demo_07_deburring"), "environment/pylone.srdf"))
    workpiece = pin.SE3(np.eye(3), np.array([0.45, -0.116, 0.739]))
    out = {}
    for h in root.getroot().findall("handle"):
        p = h.find("position")
        values = np.array(f"{p.get('xyz')} {p.get('xyzw')}".split(), float)
        values[3:] /= np.linalg.norm(values[3:])
        out[h.get("name")] = (
            workpiece * pin.XYZQUATToSE3(values),
            float(h.get("clearance")),
        )
    return out


def world_force(run, rotations, free):
    """Contact force in the world frame.

    The sensor also carries the weight of the tool: weight and offset are fitted
    on the free motion before the first insertion and removed.
    """
    wrench = run.data["wrench"]
    # The recorded topic is the raw sensor; the authors' FTCalibrationFilter turns
    # the sign (invert_forces: true) to get the force of the workpiece on the tool.
    f = -np.c_[[np.interp(run.t, wrench[:, 0], c) for c in wrench[:, 1:4].T]].T
    down = rotations.transpose(0, 2, 1) @ np.array([0.0, 0.0, -1.0])
    basis = np.concatenate(
        [down[..., None], np.tile(np.eye(3), (len(f), 1, 1))], axis=2
    )
    x = np.linalg.lstsq(basis[free].reshape(-1, 4), f[free].reshape(-1), rcond=None)[0]
    rest = f - basis @ x
    print(
        f"  sensor: weight {x[0]:.3f} N, offset {np.round(x[1:], 3)} N,"
        f" free-motion residual {rms(rest[free]):.3f} N per axis"
    )
    return np.einsum("nij,nj->ni", rotations, rest)


def deburring(run):
    model = run.models().robot_model
    refs, known = run.data["refs"], handles()
    used = refs[:, 1] + BUFFER_DELAY
    force_ref = np.linalg.norm(refs[:, 16:19], axis=1)
    w_force, w_position = refs[:, 19:22].max(1), refs[:, 22]
    turn, tool = run.poses(model, TOOL)
    turn_sensor, _ = run.poses(model, SENSOR)
    level = w_position.max()
    first = used[np.argmax(w_position >= level)]
    contact = world_force(run, turn_sensor, run.t < first)
    rate = 1 / np.median(np.diff(run.t))
    smooth = filtfilt(*butter(2, 10 / (rate / 2)), contact, axis=0)

    on = (force_ref > 0.999 * force_ref.max()) & (w_force > 0)
    edges = np.flatnonzero(np.diff(np.r_[0, on.astype(int), 0]))
    phases = list(zip(edges[::2], edges[1::2] - 1))
    print(f"  constant-force phases: {len(phases)}, set point {force_ref.max():.1f} N")
    passed = 0
    for name, (a, b) in zip(HOLES, phases):
        handle, clearance = known[name]
        axis = handle.rotation[:, 0]
        # Approach: from the last rise of the position weight to the force phase.
        # HPP ends 105 mm before the hole (its gripper frame is 25 mm ahead of the
        # tool link); the insertion then passes through the pregrasp at -80 mm.
        high = a - 1 - np.argmax(w_position[a - 1 :: -1] >= level)
        start = high - np.argmax(w_position[high::-1] < level) + 1
        near = (run.t >= used[start]) & (run.t <= used[a])
        pregrasp = handle.translation - clearance * axis
        gap = np.linalg.norm(tool[near] - pregrasp, axis=1).min()
        s = (run.t >= used[a]) & (run.t <= used[b])
        offset = tool[s] - handle.translation
        depth = offset @ axis
        lateral = np.linalg.norm(offset - np.outer(depth, axis), axis=1)
        f = -(smooth[s] @ axis)
        side = np.linalg.norm(smooth[s] + np.outer(f, axis), axis=1)
        goal = force_ref.max()
        z = turn[s][:, :, 2]
        local = z @ handle.rotation
        sign = np.sign(np.median(local[:, 0]))
        tilt = np.degrees(np.arccos(np.clip(sign * local[:, 0], -1, 1)))
        tilted = tilt > 2
        angle = np.unwrap(np.arctan2(local[tilted, 2], local[tilted, 1]))
        turns = abs(angle[-1] - angle[0]) / (2 * np.pi) if tilted.sum() > 1 else 0.0
        checks = {
            "a": gap <= 0.010,
            "b": lateral.max() <= 0.003 and np.abs(depth).max() <= 0.005,
            "c": abs(f.mean() - goal) <= 0.3 * goal
            and rms(f - goal) <= WORST_PAPER_RMSE,
            "d": abs(tilt.max() - 7.5) <= 2.5 and turns >= 1,
            "e": np.mean(f > 1) >= 0.95,
        }
        failed = "".join(k for k, ok in checks.items() if not ok)
        passed += not failed
        print(
            f"  {name:20s} {np.ptp(run.t[s]):5.1f} s | pregrasp {gap * 1e3:5.1f} mm |"
            f" lateral max {lateral.max() * 1e3:5.1f} mm |"
            f" depth {depth.min() * 1e3:+5.1f}..{depth.max() * 1e3:+5.1f} mm |"
            f" force mean {f.mean():5.1f} N RMSE {rms(f - goal):5.2f} N"
            f" tangential {side.mean():4.1f} N | tilt max {tilt.max():4.1f} deg,"
            f" {turns:4.1f} turns | contact {np.mean(f > 1) * 100:5.1f} % |"
            f" {'PASS' if not failed else 'FAIL ' + failed}"
        )
    print(f"  holes passed: {passed} of {len(HOLES)}")
    return verdict("C4", passed == len(HOLES))


def main():
    what, path = sys.argv[1:3]
    print(f"[{what}] {Path(path).name}")
    checks = {"pd": pd, "mpc": mpc, "collision": collision, "deburring": deburring}
    sys.exit(0 if checks[what](Run(path)) else 1)


if __name__ == "__main__":
    main()
