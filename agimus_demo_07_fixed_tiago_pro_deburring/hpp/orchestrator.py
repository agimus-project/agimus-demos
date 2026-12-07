"""
HPP deburring orchestrator for TIAGo Pro — fixed base (right arm only).

Provides an interactive interface for step-by-step planning and execution:
    o = Orchestrator()
    o.plan()             # run HPP planner (generates qpg, qg, p1, p2, p3)
    o.execute()          # sample + publish trajectory to MPC
    o.plan_and_execute() # both in sequence

Staged mocap correction (one-shot, instead of the continuous
mocap_mpc_corrector.py stream — see hpp/orchestrator.py's "Staged mocap
correction" section for why):
    o.connect_mocap()
    o.plan()
    o.execute([o.p1])                     # blind approach to qpg
    o.correct_alignment_from_mocap()      # measure + replan p1_correction, p2
    o.update_reversals()                  # rebuild p3, p1_correction_reverse, p4
    o.execute([o.p1_correction, o.p2, o.p3, o.p1_correction_reverse, o.p4])
or in one call: o.plan_and_execute_staged().

Run via orchestrator_node.py (sources both ros2_config.sh and hpp_config.sh).
"""

import os
import shutil
import signal
import subprocess
import sys
import glob
import tempfile
import time
import xml.etree.ElementTree as ET
from math import ceil

import numpy as np
import pinocchio as pin
import yaml

# ── Make agimus_msgs / rclpy importable from HPP environment ──────────────────
for _p in sorted(
    glob.glob("/home/gepetto/ros2_ws/install/*/lib/python3*/site-packages")
    + glob.glob("/home/gepetto/agimus_deps_ws/install/*/lib/python3*/site-packages")
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from pyhpp.manipulation import Device, urdf  # noqa: E402
from pyhpp.manipulation import Graph, Problem, TransitionPlanner  # noqa: E402
from pyhpp.manipulation.constraint_graph_factory import ConstraintGraphFactory  # noqa: E402
from pyhpp.manipulation.security_margins import SecurityMargins  # noqa: E402
from pyhpp.constraints import ComparisonType, ComparisonTypes, LockedJoint  # noqa: E402
from pyhpp.core import RandomShortcut, SplineGradientBased_bezier3  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy  # noqa: E402
from agimus_msgs.msg import MpcInput, MpcEEInput  # noqa: E402
from control_msgs.msg import DynamicJointState  # noqa: E402
from controller_manager_msgs.srv import SwitchController  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402


# ── Constants ─────────────────────────────────────────────────────────────────

_HPP_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_DIR = os.path.join(_HPP_DIR, "..")
ROBOT_SRDF = os.path.join(_HPP_DIR, "tiago_pro.srdf")
PYLONE_SRDF = os.path.join(_HPP_DIR, "pylone.srdf")
PYLONE_URDF = os.path.join(_PKG_DIR, "urdf", "pylone.urdf")
GROUND_SRDF = os.path.join(_HPP_DIR, "ground.srdf")
GROUND_URDF = os.path.join(_PKG_DIR, "urdf", "ground.urdf")

_CFG_FILE = os.path.join(_PKG_DIR, "config", "hpp_orchestrator_params.yaml")
with open(_CFG_FILE) as _f:
    _cfg = yaml.safe_load(_f)

DT = _cfg["trajectory"]["dt"]
TIME_SCALE = _cfg["trajectory"]["time_scale"]

_PYLONE_POSE_FILE = os.path.join(_PKG_DIR, "config", "pylone_pose.yaml")

HANDLE_NAME = _cfg["handle"]["name"]

LEFT_ARM_TUCK = _cfg["tuck"]["left_arm"]
RIGHT_ARM_TUCK = _cfg["tuck"]["right_arm"]

# ── MPC weights / gain scheduling ─────────────────────────────────────────────
# One weight set per stage, same split as agimus_demo_07_deburring (Panda).
# See hpp_orchestrator_params.yaml `weights:` for which leg uses which stage.
STAGE_FREE = "follow_joint_trajectory"
STAGE_INSERT = "insert_retract_tool"
STAGE_CONTACT = "deburring_motion"
WEIGHT_STAGES = (STAGE_FREE, STAGE_INSERT, STAGE_CONTACT)


def _parse_stage_weights(w: dict) -> dict:
    """yaml stage block -> {field: np.ndarray | float}, keyed by the
    MpcInput fields they feed (w_pose = [trans(3), rot(3)])."""
    return {
        "w_q": np.array(w["w_q"], dtype=float),
        "w_qdot": np.array(w["w_qdot"], dtype=float),
        "w_qddot": np.array(w["w_qddot"], dtype=float),
        "w_robot_effort": np.array(w["w_effort"], dtype=float),
        "w_collision_avoidance": float(w["w_collision"]),
        # Default 0.0 (not 30.0, the OCP yaml's own fallback): an orchestrator
        # config predating this key shouldn't silently turn the cost on.
        "w_nullspace_pos": float(w.get("w_nullspace_pos", 0.0)),
        "w_pose": np.concatenate(
            [
                np.array(w["w_frame_trans"], dtype=float),
                np.array(w["w_frame_rot"], dtype=float),
            ]
        ),
        # Force-tracking weight on the contact frame, as the Panda demo's
        # w_desired_force: 3 linear components, torques padded with 0 ->
        # MpcEEInput.w_force (6). Default 0 = no force cost for that stage.
        "w_force": np.concatenate(
            [np.array(w.get("w_desired_force", [0.0] * 3), dtype=float), np.zeros(3)]
        ),
    }


def _interpolate_weights(w1: dict, w2: dict, alpha: float) -> dict:
    """Linear blend (1 - alpha) * w1 + alpha * w2, field by field — the same
    rule as agimus_controller.trajectory.interpolate_weights (Panda demo)."""
    alpha = float(np.clip(alpha, 0.0, 1.0))
    return {k: (1.0 - alpha) * w1[k] + alpha * w2[k] for k in w1}


def _weights_equal(w1: dict, w2: dict) -> bool:
    return all(np.allclose(w1[k], w2[k]) for k in w1)


def _reload_weights():
    """Re-read the per-stage MPC weights and the blend time from
    hpp_orchestrator_params.yaml into the module globals. Called at the top of
    execute() so tuning the yaml doesn't need an orchestrator restart."""
    global STAGE_WEIGHTS, WEIGHT_INTERP_TIME
    with open(_CFG_FILE) as f:
        w = yaml.safe_load(f)["weights"]
    missing = [s for s in WEIGHT_STAGES if s not in w]
    if missing:
        raise KeyError(
            f"hpp_orchestrator_params.yaml weights: missing stage(s) {missing} — "
            f"expected {list(WEIGHT_STAGES)} plus schedule.interpolation_time"
        )
    WEIGHT_INTERP_TIME = float(w["schedule"]["interpolation_time"])
    STAGE_WEIGHTS = {s: _parse_stage_weights(w[s]) for s in WEIGHT_STAGES}
    print(f"  weights: blend {WEIGHT_INTERP_TIME:g}s between stages")
    for s, sw in STAGE_WEIGHTS.items():
        print(
            f"    {s:<24} w_q={sw['w_q'][0]:g} w_qdot={sw['w_qdot'][0]:g} "
            f"w_qddot={sw['w_qddot'][0]:g} w_effort={sw['w_robot_effort'][0]:g} "
            f"w_frame_trans={sw['w_pose'][0]:g} w_frame_rot={sw['w_pose'][3]:g} "
            f"w_nullspace_pos={sw['w_nullspace_pos']:g} "
            f"w_desired_force={sw['w_force'][:3].tolist()}"
        )


STAGE_WEIGHTS = None
WEIGHT_INTERP_TIME = None
_reload_weights()


# ── Linear insertion / retraction (Panda insert_retract_tool port) ────────────
def _reload_insertion():
    """Re-read hpp_orchestrator_params.yaml `insertion:` (see there). Called
    at the top of execute() alongside _reload_weights()."""
    global INSERTION_MODE, INSERT_LIN_VEL, INSERT_LIN_ACC, INSERT_LIN_JERK
    with open(_CFG_FILE) as f:
        c = yaml.safe_load(f).get("insertion", {})
    INSERTION_MODE = c.get("mode", "linear")
    if INSERTION_MODE not in ("linear", "hpp"):
        raise ValueError(
            f"hpp_orchestrator_params.yaml insertion.mode: {INSERTION_MODE!r} "
            "(expected 'linear' or 'hpp')"
        )
    INSERT_LIN_VEL = float(c.get("linear_vel", 0.1))
    INSERT_LIN_ACC = float(c.get("linear_acc", 0.07))
    INSERT_LIN_JERK = float(c.get("linear_jerk", 1.0))
    print(
        f"  insertion: mode={INSERTION_MODE} vel={INSERT_LIN_VEL:g} m/s "
        f"acc={INSERT_LIN_ACC:g} m/s^2 jerk={INSERT_LIN_JERK:g} m/s^3"
    )


INSERTION_MODE = INSERT_LIN_VEL = INSERT_LIN_ACC = INSERT_LIN_JERK = None
_reload_insertion()


def _s_curve_profile(
    dist: float, v_max: float, a_max: float, j_max: float, dt: float
) -> np.ndarray:
    """Jerk-limited (7-phase) S-curve progress s(t) in [0, 1] sampled every
    dt, for a move of length `dist` — same profile family as the Panda
    demo's SCurveGenerator, with two fixes that matter for ~cm insertions:

    * Short moves: if `dist` is too short to reach v_max (with Panda's
      defaults anything under ~0.15 m — i.e. every insertion), the peak
      velocity is lowered so the profile still ends AT REST. SCurveGenerator
      instead keeps v_max with a negative cruise time and renormalises,
      ending a 3 cm move at ~0.03 m/s.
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


_c = _cfg["contact"]
FORCE_FRAME_ID = _c["frame_id"]

# ── Metal deburring (port of Panda MetalDeburringPathGenerator) ──────────────
# After the linear insertion (p2) reaches qg, the deburring_motion stage holds
# the arm STATIONARY at qg (no tool-joint sweep; the spindle runs, see SPINDLE)
# while the force reference follows the Panda metal profile:
#   positioning : 0 -> positioning_force over positioning_time
#   deburring   : positioning_force -> deburring_force at force_rate_up,
#                 hold, -> positioning_force at force_rate_down, all within
#                 deburring_time (Panda: the duration of the tool-joint sweep)
#   unload      : positioning_force -> 0 at force_rate_down (TIAGo addition;
#                 Panda keeps positioning_force until the stage blend)
# Then p3 retracts from qg. Per-hole overrides:
# metal_deburring.holes[<handle name>] (see yaml).
METAL_KEYS = (
    "positioning_time",
    "positioning_force",
    "deburring_time",
    "deburring_force",
    "force_rate_up",
    "force_rate_down",
)
HOLE_OVERRIDE_KEYS = METAL_KEYS + ("w_desired_force",)


def _reload_metal():
    """Re-read hpp_orchestrator_params.yaml `metal_deburring:` and apply the
    current hole's overrides (metal_deburring.holes[HANDLE_NAME]). Called at
    the top of execute() alongside _reload_weights()."""
    global METAL
    with open(_CFG_FILE) as f:
        c = yaml.safe_load(f)["metal_deburring"]
    missing = [k for k in METAL_KEYS if k not in c]
    if missing:
        raise KeyError(
            f"hpp_orchestrator_params.yaml metal_deburring: missing {missing}"
        )
    override = (c.get("holes") or {}).get(HANDLE_NAME) or {}
    unknown = sorted(set(override) - set(HOLE_OVERRIDE_KEYS))
    if unknown:
        raise KeyError(
            f"metal_deburring.holes[{HANDLE_NAME!r}]: unknown key(s) {unknown} — "
            f"allowed: {list(HOLE_OVERRIDE_KEYS)}"
        )
    m = {k: float(override.get(k, c[k])) for k in METAL_KEYS}
    w_f = override.get("w_desired_force")
    # None -> use weights.deburring_motion.w_desired_force
    m["w_force"] = (
        None
        if w_f is None
        else np.concatenate([np.array(w_f, dtype=float), np.zeros(3)])
    )
    for k in ("force_rate_up", "force_rate_down"):
        if m[k] <= 0.0:
            raise ValueError(f"metal_deburring.{k} must be > 0 (got {m[k]})")
    if m["deburring_force"] < m["positioning_force"]:
        raise ValueError("metal_deburring.deburring_force must be >= positioning_force")
    METAL = m
    print(
        f"  metal deburring [{HANDLE_NAME}{' (hole override)' if override else ''}]: "
        f"positioning {m['positioning_force']:g} N / {m['positioning_time']:g}s, "
        f"deburring {m['deburring_force']:g} N, rate +{m['force_rate_up']:g}/"
        f"-{m['force_rate_down']:g} N/s, deburring_time {m['deburring_time']:g}s"
        + (f", w_desired_force {w_f}" if w_f is not None else "")
    )


def _metal_force_ramp(f_start, f_target, f_end, n_steps, rate_up, rate_down):
    """Port of MetalDeburringPathGenerator._compute_force_ramp(): ramp
    f_start -> f_target at rate_up, hold, ramp toward f_end at rate_down, in
    exactly n_steps samples of DT."""
    n_up = ceil((f_target - f_start) / rate_up / DT)
    n_down = abs(ceil((f_end - f_target) / rate_down / DT))
    n_hold = n_steps - (n_up + n_down)
    if n_hold < 0:
        raise ValueError(
            f"Force ramping time is too long ({(n_up + n_down) * DT:.2f}s for a "
            f"{n_steps * DT:.2f}s segment). Increase metal_deburring.force_rate_up/"
            "_down, or lengthen the segment (positioning_time / deburring_time)."
        )
    up = f_start + rate_up * np.arange(n_up) * DT
    hold = np.full(n_hold, float(f_target))
    down = f_target - rate_down * np.arange(n_down) * DT
    return np.concatenate([up, hold, down])


METAL = None
_reload_metal()


# ── Spindle (pal-atc tool velocity controller) ───────────────────────────────
def _reload_spindle():
    """Re-read hpp_orchestrator_params.yaml `spindle:`. Called at the top of
    execute() alongside _reload_weights()."""
    global SPINDLE
    with open(_CFG_FILE) as f:
        c = yaml.safe_load(f).get("spindle") or {}
    SPINDLE = {
        "enabled": bool(c.get("enabled", False)),
        "controller": c.get("controller", "gripper_right_forward_controller_vel"),
        "effort_controller": c.get(
            "effort_controller", "gripper_right_controller_effort"
        ),
        "speed": float(c.get("speed", 0.0)),
    }
    print(
        f"  spindle: {'on' if SPINDLE['enabled'] else 'DISABLED'}, "
        f"speed {SPINDLE['speed']:g} via {SPINDLE['controller']}"
    )


SPINDLE = None
_reload_spindle()

# ── Optional rosbag recording around execute() ───────────────────────────────
# Opt in per-call with execute(record=True) (or record="sometag"), or set
# o.record = True once for the session. Bags land in <source>/plot/runs/ and
# feed plot/plot_force_profile.py directly — no second terminal needed.
#
# realpath (not _PKG_DIR): `plot/` is NOT in CMakeLists' INSTALL_TO_SHARE, so
# under --symlink-install the installed orchestrator.py is a symlink back to
# the source tree — resolving it lands the runs next to plot_force_profile.py
# instead of in an install-space `plot/` that nothing else looks at.
_SRC_PKG_DIR = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
_RUNS_DIR = os.path.join(_SRC_PKG_DIR, "plot", "runs")
_PLOT_SCRIPT = os.path.join(_SRC_PKG_DIR, "plot", "plot_force_profile.py")
RECORD_TOPICS = [
    "/mpc_input",  # reference trajectory + target force ramp (ee_inputs[FT].force)
    "/sensor_with_force",  # measured state + force (contacts[FT].wrench) + contact.active
    "/sensor",  # 1 kHz raw robot state published by the LFC
    "/ocp_x0",  # augmented x0 actually fed to the solver
    "/control",  # commanded feedforward torque + Riccati gain, and
    # (since the next_states refactor) xs[k+1] for the
    # LFC's u2/u3 reference interpolation -- no longer
    # a separate /mpc_x_next topic.
    "/lfc_debug",  # LFC 1 kHz internals: alpha, q/v_ref, u_ff,
    # u_fb raw/filt, u_cmd, force_blend, u_fb_force
    "/ocp_solve_time",  # OCP solve compute time
    "/mpc_debug",  # KKT norm, solver iters
]


class _TrajectoryPublisherNode(Node):
    """One-shot ROS2 node that publishes pre-computed MpcInput messages.

    Publishing is driven by an explicit deadline loop in Orchestrator.execute()
    (see there), NOT a rclpy timer: the old ``create_timer(DT)`` + ``spin_once
    + time.sleep(DT)`` combo actually ran at ~DT + overhead ≈ 20 ms → 49 Hz
    instead of 100 Hz, so the reference trajectory played at half speed and the
    OCP over-predicted joint velocity ~2x (see the phantom-velocity notes).
    """

    def __init__(self, messages: list):
        super().__init__("hpp_trajectory_publisher")
        self._messages = messages
        self._idx = 0
        qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub = self.create_publisher(MpcInput, "mpc_input", qos)
        self.get_logger().info(
            f"Publishing {len(self._messages)} trajectory points at {1 / DT:.0f} Hz …"
        )
        self._done = False

    def _publish_next(self):
        if self._idx >= len(self._messages):
            if not self._done:
                self.get_logger().info("Trajectory fully published.")
                self._done = True
            return
        self._pub.publish(self._messages[self._idx])
        self._idx += 1


class Orchestrator:
    """
    Interactive orchestrator for HPP deburring planning and MPC execution.
    Fixed-base version: only the right arm (7 DOF) is actuated.

    Usage (in IPython):
        o = Orchestrator()
        o.plan()
        o.execute()
    """

    def __init__(self, ros_node: Node = None):
        self._ros_node = ros_node
        self.p1 = self.p2 = self.p3 = self.p4 = None
        self._messages = None
        # Cost weights of the last MpcInput published (the final hold of the
        # previous execute()) — the blend start for the next run's first leg.
        # None until something is published: no blend before the first leg.
        self._last_weights = None
        self._spindle_events = {}
        self._spindle_pub = None
        # Set True to auto-record every execute() run (see RECORD_TOPICS /
        # execute(record=...)). Per-call `record=` overrides this.
        self.record = False
        # Seconds to keep `ros2 bag record` running after the trajectory
        # finishes publishing, before SIGINT -- so a manual disturbance done
        # right after the motion (e.g. pushing the end-effector) lands in the
        # same bag. Per-call `record_linger=` overrides this. Ctrl-C during
        # the linger stops it early.
        self.record_linger = 0.0

        print("Loading HPP model …")
        self._setup_model()
        print("Building constraint graph …")
        self._setup_graph()
        print("Orchestrator ready.  Call plan() to start.\n")

    # ── Model setup ───────────────────────────────────────────────────────────

    @staticmethod
    def _fetch_robot_urdf(timeout: float = 10.0) -> str:
        """Return the URDF string from /robot_description (transient_local topic)."""
        from std_msgs.msg import String

        node = rclpy.create_node("_hpp_urdf_fetcher")
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        urdf_str = None

        def _cb(msg):
            nonlocal urdf_str
            urdf_str = msg.data

        node.create_subscription(String, "/robot_description", _cb, qos)
        t0 = time.time()
        while urdf_str is None and time.time() - t0 < timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()

        if urdf_str is None:
            raise RuntimeError(
                f"Timed out after {timeout}s waiting for /robot_description. "
                "Is the simulation running?"
            )
        return urdf_str

    @staticmethod
    def _strip_sc_capsules(urdf_str: str) -> str:
        """Remove the '_link_sc' simplified capsules from the URDF.

        These capsules exist for the MPC's soft, distance-based collision
        avoidance and are deliberately oversized for that purpose — they are
        not meant to be hard pass/fail collision geometry for the HPP
        planner, which should check against the real link geometry instead.
        """
        root = ET.fromstring(urdf_str)
        for link in list(root.findall("link")):
            if link.get("name", "").endswith("_link_sc"):
                root.remove(link)
        for joint in list(root.findall("joint")):
            child = joint.find("child")
            if child is not None and child.get("link", "").endswith("_link_sc"):
                root.remove(joint)
        return ET.tostring(root, encoding="unicode")

    def _setup_model(self):
        urdf_str = self._fetch_robot_urdf()
        urdf_str = self._strip_sc_capsules(urdf_str)
        _tmp = tempfile.NamedTemporaryFile(suffix=".urdf", delete=False, mode="w")
        _tmp.write(urdf_str)
        _tmp.close()

        # Inject 3 cm deburring tool collision geometry at the EE.
        # The tool extends along -Z of gripper_right_tool_holder (= into the hole at grasp).
        # At qg: tool tip is 1 cm inside the hole face.  At qpg: tool tip is 3 cm outside.
        _tool_snippet = (
            '<link name="deburring_tool">'
            '<collision><origin xyz="0 0 -0.015" rpy="0 0 0"/>'
            '<geometry><cylinder radius="0.008" length="0.03"/></geometry>'
            "</collision></link>"
            '<joint name="deburring_tool_joint" type="fixed">'
            '<parent link="gripper_right_tool_holder"/>'
            '<child link="deburring_tool"/>'
            '<origin xyz="0 0 0" rpy="0 0 0"/>'
            "</joint>"
        )
        with open(_tmp.name, "r") as _f:
            _urdf_with_tool = _f.read().replace(
                "</robot>", _tool_snippet + "\n</robot>"
            )
        with open(_tmp.name, "w") as _f:
            _f.write(_urdf_with_tool)

        robot = Device("tiago_pro")
        # anchor = fixed base, only arm joints have DOF
        urdf.loadModel(
            robot,
            0,
            "tiago_pro",
            "anchor",
            f"file://{_tmp.name}",
            ROBOT_SRDF,
            pin.SE3.Identity(),
        )
        os.unlink(_tmp.name)
        urdf.loadModel(
            robot,
            0,
            "ground",
            "anchor",
            GROUND_URDF,
            GROUND_SRDF,
            pin.SE3.Identity(),
        )
        urdf.loadModel(
            robot,
            0,
            "pylone",
            "freeflyer",
            PYLONE_URDF,
            PYLONE_SRDF,
            pin.SE3.Identity(),
        )

        self.robot = robot
        model = robot.model()
        self.model = model

        def _idx(name):
            return model.joints[model.getJointId(name)].idx_q

        self._left_arm_idx = _idx("tiago_pro/arm_left_1_joint")
        self._right_arm_idx = _idx("tiago_pro/arm_right_1_joint")
        self._pylone_idx = _idx("pylone/root_joint")

        with open(_PYLONE_POSE_FILE) as _pf:
            _pc = yaml.safe_load(_pf)
        _px = _pc["pylone_x"]
        _py = _pc["pylone_y"]
        _pz = _pc["pylone_z"]
        _pq = _pc.get("pylone_quat", [0.0, 0.0, 0.0, 1.0])

        self._set_pylone_bounds(_px, _py, _pz)

        _handle = robot.handles()[HANDLE_NAME]
        _R = np.array(
            [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
        )  # Rx(-90°): handle Z = world +Y
        _handle.localPosition = pin.SE3(_R, _handle.localPosition.translation)
        _handle.mask = [True, True, True, True, True, True]
        _handle.approachingDirection = np.array([0, 0, 1])

        li = self._left_arm_idx
        ri = self._right_arm_idx
        pi = self._pylone_idx

        self.q_init = pin.neutral(model).copy()
        self._left_arm_lock_values = list(LEFT_ARM_TUCK)
        self.q_init[li : li + 7] = LEFT_ARM_TUCK
        self.q_init[ri : ri + 7] = RIGHT_ARM_TUCK
        self.q_init[pi : pi + 3] = [_px, _py, _pz]
        self.q_init[pi + 3 : pi + 7] = _pq

        self._pin_data = model.createData()
        ee_frame_name = "tiago_pro/gripper_right_tool_holder"
        self._ee_frame_id = model.getFrameId(ee_frame_name)
        if self._ee_frame_id == model.nframes:
            raise RuntimeError(f"Frame '{ee_frame_name}' not found in model")

    def _set_pylone_bounds(self, x, y, z, margin: float = 0.001):
        """Lock pylone position with tight bounds so HPP cannot move it."""
        self.robot.setJointBounds(
            "pylone/root_joint",
            [
                x - margin,
                x + margin,
                y - margin,
                y + margin,
                z - margin,
                z + margin,
                -float("Inf"),
                float("Inf"),
                -float("Inf"),
                float("Inf"),
                -float("Inf"),
                float("Inf"),
                -float("Inf"),
                float("Inf"),
            ],
        )

    # ── Constraint graph setup ─────────────────────────────────────────────────

    def _setup_graph(self):
        robot = self.robot
        model = self.model

        problem = Problem(robot)
        graph = Graph("robot", robot, problem)
        factory = ConstraintGraphFactory(graph)
        graph.maxIterations(40)
        graph.errorThreshold(1e-3)
        factory.setGrippers(["tiago_pro/gripper"])
        factory.setObjects(["pylone"], [[HANDLE_NAME]], [[]])
        factory.generate()

        self._transition_approach = graph.getTransition(
            f"tiago_pro/gripper > {HANDLE_NAME} | f_01"
        )
        self._transition_insert = graph.getTransition(
            f"tiago_pro/gripper > {HANDLE_NAME} | f_12"
        )

        _cts = ComparisonTypes()
        _cts[:] = [ComparisonType.EqualToZero]

        def _lock(joint_name, value):
            j = model.joints[model.getJointId(joint_name)]
            if j.nq == 2 and j.nv == 1:
                locked_val = np.array([np.cos(value), np.sin(value)])
            else:
                locked_val = np.array([value])
            return LockedJoint(robot, joint_name, locked_val, _cts)

        locked = []
        locked.append(_lock("tiago_pro/torso_lift_joint", 0.0))
        for wheel in [
            "wheel_front_left_joint",
            "wheel_front_right_joint",
            "wheel_rear_left_joint",
            "wheel_rear_right_joint",
        ]:
            locked.append(_lock(f"tiago_pro/{wheel}", 0.0))
        for i, val in enumerate(self._left_arm_lock_values):
            locked.append(_lock(f"tiago_pro/arm_left_{i + 1}_joint", val))
        for name in [
            "gripper_left_finger_joint",
            "gripper_left_inner_finger_left_joint",
            "gripper_left_fingertip_left_joint",
            "gripper_left_inner_finger_right_joint",
            "gripper_left_fingertip_right_joint",
            "gripper_left_outer_finger_right_joint",
            "gripper_right_tool_mount_joint",
        ]:
            locked.append(_lock(f"tiago_pro/{name}", 0.0))
        locked.append(_lock("tiago_pro/head_1_joint", 0.0))
        locked.append(_lock("tiago_pro/head_2_joint", 0.0))

        graph.addNumericalConstraintsToGraph(locked)

        sm = SecurityMargins(problem, factory, ["tiago_pro", "pylone"], robot)
        sm.setSecurityMarginBetween("tiago_pro", "pylone", 0.02)
        sm.apply()

        # Insert: no margin at all (gripper enters the hole)
        for jname in model.names:
            if "tiago_pro" in jname:
                graph.setSecurityMarginForTransition(
                    self._transition_insert, jname, "pylone/root_joint", float("-inf")
                )

        # Approach: gripper/tool need to get closer than the 2 cm global margin to reach qpg.
        # Keep 2 cm for arm joints; use 1 cm for gripper/tool so the path stays finite.
        for jname in model.names:
            if "tiago_pro" in jname and (
                "gripper_right" in jname or "deburring_tool" in jname
            ):
                graph.setSecurityMarginForTransition(
                    self._transition_approach, jname, "pylone/root_joint", 0.01
                )

        graph.initialize()

        self.problem = problem
        self.graph = graph

    # ── Planning ──────────────────────────────────────────────────────────────

    def plan(self, max_attempts: int = 50) -> bool:
        """Generate qpg (collision-free), qg, and plan p1, p2, p3, p4."""
        shooter = self.problem.configurationShooter()
        qpg = None
        n_ik_fail = 0
        n_collision_fail = 0
        collision_pair_counts = {}
        for i in range(max_attempts):
            q = shooter.shoot()
            res, q_cand, err = self.graph.generateTargetConfig(
                self._transition_approach, self.q_init, q
            )
            if not res:
                n_ik_fail += 1
                continue
            pv = self._transition_approach.pathValidation()
            res, report = pv.validateConfiguration(q_cand)
            if not res:
                n_collision_fail += 1
                key = str(report)
                collision_pair_counts[key] = collision_pair_counts.get(key, 0) + 1
                continue
            qpg = q_cand
            print(f"  qpg found at attempt {i}, err={err:.2e}")
            break

        if qpg is None:
            print(f"Failed to find collision-free qpg in {max_attempts} attempts.")
            print(f"  IK/reachability failures: {n_ik_fail}")
            print(f"  Collision failures:       {n_collision_fail}")
            for key, count in sorted(
                collision_pair_counts.items(), key=lambda kv: -kv[1]
            ):
                print(f"    [{count}x] {key}")
            return False

        self.qpg = qpg

        res, qg, err = self.graph.generateTargetConfig(
            self._transition_insert, qpg, qpg
        )
        print(f"  qg: res={res}, err={err:.2e}")
        if not res:
            print("Failed to generate qg.")
            return False

        self.problem.constraintGraph(self.graph)
        planner = TransitionPlanner(self.problem)
        planner.maxIterations(5000)

        planner.setTransition(self._transition_approach)
        q_goal = np.zeros((1, self.robot.configSize()), order="F")
        q_goal[0, :] = qpg
        print("Planning p1 (approach) …")
        p1 = planner.planPath(self.q_init, q_goal, True)
        print("  p1 found.")

        shortcut = RandomShortcut(self.problem)
        spline_opt = SplineGradientBased_bezier3(self.problem)

        try:
            for i in range(3):
                p1_new = shortcut.optimize(p1)
                tr_before = p1.timeRange()
                tr_after = p1_new.timeRange()
                dt = (tr_before.second - tr_before.first) - (
                    tr_after.second - tr_after.first
                )
                p1 = p1_new
                print(
                    f"  p1 shortcut pass {i + 1}/3: {tr_after.second - tr_after.first:.2f} s  (−{dt:.2f} s)"
                )
                if dt < 1e-3:
                    break
        except Exception as e:
            print(f"  p1 shortcut failed: {e}")
        try:
            p1 = spline_opt.optimize(p1)
            tr = p1.timeRange()
            print(f"  p1 spline: {tr.second - tr.first:.2f} s")
        except Exception as e:
            print(f"  p1 spline optimisation failed: {e}")

        planner.setTransition(self._transition_insert)
        q_goal[0, :] = qg
        print("Planning p2 (insertion) …")
        p2 = planner.planPath(qpg, q_goal, True)
        print("  p2 found.")

        try:
            p2 = shortcut.optimize(p2)
            tr = p2.timeRange()
            print(f"  p2 shortcut: {tr.second - tr.first:.2f} s")
        except Exception as e:
            print(f"  p2 shortcut failed: {e}")
        try:
            p2 = spline_opt.optimize(p2)
            tr = p2.timeRange()
            print(f"  p2 spline: {tr.second - tr.first:.2f} s")
        except Exception as e:
            print(f"  p2 spline optimisation failed: {e}")

        p3 = p2.reverse()
        print("  p3 ready (retraction, reversed from optimised p2).")
        p4 = p1.reverse()
        print("  p4 ready (retreat, reversed from optimised p1).")

        self.p1 = p1
        self.p2 = p2
        self.p3 = p3
        self.p4 = p4
        self.qpg = qpg
        self.qg = qg
        return True

    # ── Staged mocap correction ─────────────────────────────────────────────────
    #
    # Alternative to the continuous mocap_mpc_corrector.py stream: instead of
    # re-injecting a fresh correction into the OCP at every mocap frame
    # (which can push the target outside the joint limits), take ONE mocap
    # reading while the robot is stationary at qpg, then replan the
    # *alignment* to a corrected qpg, and only then replan the insertion
    # (p2) from that newly-aligned pose.

    def correct_alignment_from_mocap(
        self, n_samples: int = 10, sample_dt: float = 0.05
    ) -> bool:
        """Measure the FK-vs-real bias at the end effector via mocap, replan
        a short realignment leg (through _transition_approach) from the
        current qpg to a bias-compensated qpg, then replan p2 (insertion)
        from that corrected qpg.

        Call this after executing p1 — the robot must be stationary at qpg
        for both the mocap reading and the FK-of-actual-joints reading to be
        valid. Updates self.qpg, self.qg, self.p1_correction (new leg: old
        qpg → corrected qpg), self.p2 (insertion, corrected). Leaves the
        original self.p1 and self.p4 untouched.
        """
        if not hasattr(self, "_qc"):
            print("No mocap client — call connect_mocap() first.")
            return False
        if getattr(self, "qpg", None) is None:
            print("No qpg — run plan() and execute the approach (p1) first.")
            return False

        qpg_old = self.qpg

        # ── FK-vs-real EE bias at the current (stationary) configuration ────
        try:
            q_actual = self._read_robot_config()
        except RuntimeError as e:
            print(f"correct_alignment_from_mocap: {e}")
            return False
        T_fk_ee = self._fk_ee(self._extract_active_q(q_actual))

        # qualisys.py writes NaN positions for an occluded body (and the
        # shared arrays are all-zero, i.e. an invalid quaternion, before the
        # first packet) — drop such samples instead of averaging them into
        # the pylone pose.
        def _valid(idx):
            pos = np.asarray(self._qc.getPositions()[idx], dtype=float)
            quat = np.asarray(self._qc.getOrientationQuats()[idx], dtype=float)
            return (
                np.all(np.isfinite(pos))
                and np.all(np.isfinite(quat))
                and abs(np.linalg.norm(quat) - 1.0) < 0.1
            )

        samples = []
        n_rejected = 0
        for _ in range(n_samples):
            if _valid(self._MOCAP_BASE_IDX) and _valid(self._MOCAP_EE_IDX):
                T_mocap_base = self._mocap_se3(self._MOCAP_BASE_IDX)
                T_mocap_ee = T_mocap_base.inverse() * self._mocap_se3(
                    self._MOCAP_EE_IDX
                )
                samples.append(T_mocap_ee)
            else:
                n_rejected += 1
            time.sleep(sample_dt)
        min_valid = max(1, (n_samples + 1) // 2)
        if n_rejected:
            print(
                f"  mocap: rejected {n_rejected}/{n_samples} samples "
                "(occluded body / no data)."
            )
        if len(samples) < min_valid:
            print(
                f"correct_alignment_from_mocap: only {len(samples)} valid mocap "
                f"samples (need {min_valid}) — check that tiago_base and "
                "tiago_endEffector are visible. Nothing changed."
            )
            return False

        t_mean = np.mean([s.translation for s in samples], axis=0)
        # Naive quaternion averaging — fine given the small spread expected
        # between consecutive readings of a stationary body.
        quats = np.array([pin.Quaternion(s.rotation).coeffs() for s in samples])
        quats *= np.sign(quats @ quats[0])[:, None]  # keep the same hemisphere
        q_mean = quats.mean(axis=0)
        q_mean /= np.linalg.norm(q_mean)
        T_mocap_ee = pin.XYZQUATToSE3(np.concatenate([t_mean, q_mean]))

        # Left-side correction, same convention as mocap_mpc_corrector.py:
        # T_bias = T_fk * T_mocap⁻¹ — how far FK's belief is from reality.
        T_bias = T_fk_ee * T_mocap_ee.inverse()
        dt_mm = T_bias.translation * 1000
        print(
            f"EE flex bias: {len(samples)} samples, δt = {np.round(dt_mm, 2).tolist()} mm"
        )

        # ── Bias-compensate the (already correctly localized) pylone pose,
        #    for planning purposes only — not persisted to disk ─────────────
        pi = self._pylone_idx
        T_pylone_true = pin.XYZQUATToSE3(
            np.concatenate([self.q_init[pi : pi + 3], self.q_init[pi + 3 : pi + 7]])
        )
        T_pylone_biased = T_bias * T_pylone_true
        qpin = pin.Quaternion(T_pylone_biased.rotation)
        self.update_pylone_pose(
            T_pylone_biased.translation.tolist(),
            [float(qpin.x), float(qpin.y), float(qpin.z), float(qpin.w)],
        )

        # Propagate the bias-compensated pylone slice into the seed vectors
        # below — qpg_old/self.q_init only share the pylone slice if we copy
        # it explicitly, generateTargetConfig() won't pick it up otherwise.
        qpg_old = qpg_old.copy()
        qpg_old[pi : pi + 7] = self.q_init[pi : pi + 7]

        planner = TransitionPlanner(self.problem)
        planner.maxIterations(5000)
        shortcut = RandomShortcut(self.problem)
        spline_opt = SplineGradientBased_bezier3(self.problem)
        q_goal = np.zeros((1, self.robot.configSize()), order="F")

        # ── Realign: new qpg from the bias-compensated pylone pose, reached
        #    via the margined approach transition ────────────────────────────
        res, qpg_new, err = self.graph.generateTargetConfig(
            self._transition_approach, qpg_old, qpg_old
        )
        print(f"  qpg (corrected): res={res}, err={err:.2e}")
        if not res:
            print("Failed to generate corrected qpg.")
            return False

        planner.setTransition(self._transition_approach)
        q_goal[0, :] = qpg_new
        print("Planning alignment correction (approach, corrected) …")
        p1_correction = planner.planPath(qpg_old, q_goal, True)
        print("  correction leg found.")
        try:
            p1_correction = shortcut.optimize(p1_correction)
        except Exception as e:
            print(f"  correction shortcut failed: {e}")
        try:
            p1_correction = spline_opt.optimize(p1_correction)
        except Exception as e:
            print(f"  correction spline optimisation failed: {e}")

        # ── Insertion from the newly-aligned qpg ─────────────────────────────
        res, qg_new, err = self.graph.generateTargetConfig(
            self._transition_insert, qpg_new, qpg_new
        )
        print(f"  qg (corrected): res={res}, err={err:.2e}")
        if not res:
            print("Failed to generate corrected qg.")
            return False

        planner.setTransition(self._transition_insert)
        q_goal[0, :] = qg_new
        print("Planning p2 (insertion, from corrected qpg) …")
        p2 = planner.planPath(qpg_new, q_goal, True)
        print("  p2 found.")
        try:
            p2 = shortcut.optimize(p2)
        except Exception as e:
            print(f"  p2 shortcut failed: {e}")
        try:
            p2 = spline_opt.optimize(p2)
        except Exception as e:
            print(f"  p2 spline optimisation failed: {e}")

        self.qpg = qpg_new
        self.qg = qg_new
        self.p1_correction = p1_correction
        self.p2 = p2
        print(
            "  p1_correction and p2 updated. Call update_reversals() to "
            "rebuild the retreat legs before executing."
        )
        return True

    def update_reversals(self) -> None:
        """(Re)build the retreat legs by reversing whatever forward segments
        are currently in memory: p2 (→ p3), p1_correction (→
        p1_correction_reverse, if present), and the original p1 (→ p4).

        Call this once you're done (re)planning the forward segments —
        after plan(), and again after correct_alignment_from_mocap().
        """
        self.p3 = self.p2.reverse()
        print("  p3 updated (retraction, reversed from current p2).")

        if getattr(self, "p1_correction", None) is not None:
            self.p1_correction_reverse = self.p1_correction.reverse()
            print("  p1_correction_reverse updated (undo realignment).")
        else:
            self.p1_correction_reverse = None

        self.p4 = self.p1.reverse()
        print("  p4 updated (retreat, reversed from original p1).")

    def plan_and_execute_staged(
        self, max_attempts: int = 50, n_mocap_samples: int = 10
    ) -> bool:
        """Two-phase plan/execute with a one-shot mocap correction in between.

        1. plan() then execute p1 alone (blind approach to qpg).
        2. Average n_mocap_samples mocap readings at qpg, correct the pylone
           pose, replan a short realignment leg (through the margined
           _transition_approach) to a corrected qpg, and replan p2
           (insertion) from there.
        3. update_reversals(), then execute the full sequence: p1_correction,
           p2, p3, p1_correction_reverse, p4.

        Requires connect_mocap() to have been called beforehand. For manual,
        step-by-step control (inspecting/replanning between stages), call
        plan() / execute() / correct_alignment_from_mocap() /
        update_reversals() directly instead.
        """
        if not self.plan(max_attempts=max_attempts):
            return False

        print("Executing p1 (approach) …")
        self.execute([self.p1])

        if not self.correct_alignment_from_mocap(n_samples=n_mocap_samples):
            return False
        self.update_reversals()

        print("Executing correction, p2, p3, correction reverse, p4 …")
        self.execute(
            [
                self.p1_correction,
                self.p2,
                self.p3,
                self.p1_correction_reverse,
                self.p4,
            ]
        )
        return True

    # ── Path sampling ─────────────────────────────────────────────────────────

    def _extract_active_q(self, q_full):
        """Extract the 7 right-arm joint positions from a full HPP config."""
        q = np.array(q_full)
        ri = self._right_arm_idx
        return q[ri : ri + 7].copy()

    def _active_velocity(self, q1, q2, dt):
        """Finite-difference velocity for the 7 right-arm joints."""
        return (q2 - q1) / dt

    def _sample_path(self, path):
        tr = path.timeRange()
        t_min, t_max = tr.first, tr.second
        n = max(2, int((t_max - t_min) * TIME_SCALE / DT))
        times = np.linspace(t_min, t_max, n)
        q_list = [self._extract_active_q(path.eval(t)[0]) for t in times]
        q_arr = np.array(q_list)

        dq_list = [
            self._active_velocity(q_arr[i], q_arr[i + 1], DT)
            for i in range(len(q_arr) - 1)
        ]
        dq_list.append(dq_list[-1])
        dq_arr = np.array(dq_list)

        ddq_list = [(dq_arr[i + 1] - dq_arr[i]) / DT for i in range(len(dq_arr) - 1)]
        ddq_list.append(ddq_list[-1])
        ddq_arr = np.array(ddq_list)

        return q_arr, dq_arr, ddq_arr

    def _fk_ee(self, q_arm: np.ndarray) -> pin.SE3:
        q_full = pin.neutral(self.model)
        ri = self._right_arm_idx
        q_full[ri : ri + 7] = q_arm
        pin.forwardKinematics(self.model, self._pin_data, q_full)
        pin.updateFramePlacements(self.model, self._pin_data)
        return self._pin_data.oMf[self._ee_frame_id].copy()

    def _ik_ee(
        self,
        T_target: pin.SE3,
        q_seed: np.ndarray,
        iters: int = 60,
        tol: float = 1e-5,
        q_ref: np.ndarray = None,
    ) -> np.ndarray:
        """Damped least-squares IK for the 7 right-arm joints placing
        _ee_frame_id at T_target. q_seed / return are the 7 arm values. Used
        for a tiny (~cm) perturbation of a known config — converges fast.

        q_ref (optional): secondary task pulling the arm's 1-dof redundancy
        toward q_ref in the nullspace of the tool task — keeps a sequence of
        solves (the linear insertion) from drifting along the self-motion
        manifold, and lands exactly on q_ref when FK(q_ref) == T_target."""
        if q_ref is not None:
            return self._ik_ee_ref(T_target, q_seed, q_ref, iters, tol)
        q_full = pin.neutral(self.model)
        ri = self._right_arm_idx  # config (nq) index
        vi = self.model.joints[
            self.model.getJointId("tiago_pro/arm_right_1_joint")
        ].idx_v  # velocity (nv) index — differs from ri if a multi-dof joint (pylone
        #          free-flyer) precedes the arm in the model
        q_lo = self.model.lowerPositionLimit[ri : ri + 7]
        q_hi = self.model.upperPositionLimit[ri : ri + 7]
        q = np.clip(np.array(q_seed, dtype=float), q_lo, q_hi)
        for _ in range(iters):
            q_full[ri : ri + 7] = q
            pin.forwardKinematics(self.model, self._pin_data, q_full)
            pin.updateFramePlacements(self.model, self._pin_data)
            T_cur = self._pin_data.oMf[self._ee_frame_id]
            err = pin.log6(T_cur.actInv(T_target)).vector  # 6, LOCAL to T_cur
            if np.linalg.norm(err) < tol:
                break
            J = pin.computeFrameJacobian(
                self.model, self._pin_data, q_full, self._ee_frame_id, pin.LOCAL
            )[:, vi : vi + 7]
            q = np.clip(
                q + np.linalg.solve(J.T @ J + 1e-6 * np.eye(7), J.T @ err), q_lo, q_hi
            )
        return q

    def _ik_ee_ref(self, T_target, q_seed, q_ref, iters, tol) -> np.ndarray:
        """_ik_ee with a nullspace pull toward q_ref (see _ik_ee)."""
        q_full = pin.neutral(self.model)
        ri = self._right_arm_idx
        vi = self.model.joints[
            self.model.getJointId("tiago_pro/arm_right_1_joint")
        ].idx_v
        q_lo = self.model.lowerPositionLimit[ri : ri + 7]
        q_hi = self.model.upperPositionLimit[ri : ri + 7]
        q_ref = np.asarray(q_ref, dtype=float)
        q = np.clip(np.array(q_seed, dtype=float), q_lo, q_hi)
        for _ in range(iters):
            q_full[ri : ri + 7] = q
            pin.forwardKinematics(self.model, self._pin_data, q_full)
            pin.updateFramePlacements(self.model, self._pin_data)
            T_cur = self._pin_data.oMf[self._ee_frame_id]
            err = pin.log6(T_cur.actInv(T_target)).vector
            J = pin.computeFrameJacobian(
                self.model, self._pin_data, q_full, self._ee_frame_id, pin.LOCAL
            )[:, vi : vi + 7]
            J_pinv = J.T @ np.linalg.inv(J @ J.T + 1e-6 * np.eye(6))
            step = J_pinv @ err + (np.eye(7) - J_pinv @ J) @ (q_ref - q)
            q = np.clip(q + step, q_lo, q_hi)
            if np.linalg.norm(err) < tol and np.linalg.norm(step) < tol:
                break
        return q

    def _sample_linear(self, path):
        """Linear insertion / retraction — port of the Panda demo's
        GraspPathGenerator.get_path(): the tool frame moves on a straight line
        from FK(start of `path`) to FK(end of `path`) (translation lerp,
        rotation slerp via exp3, as in Panda), timed by a jerk-limited
        S-curve (insertion.linear_vel / _acc / _jerk), starting and ending
        at rest. Only the HPP path's END CONFIGS are used, not its timing or
        shape — p2 gives qpg -> qg, p3 (= p2.reverse()) gives qg -> qpg.

        Unlike Panda (joint reference frozen at q0, only the Cartesian target
        moves), each point's joint reference is IK of the line pose, pulled in
        the nullspace toward the joint-space lerp of the two end configs —
        so q stays consistent with the tool target and the leg begins/ends
        exactly at the HPP configs (no joint jump into the next leg).

        Returns (q_arr, dq_arr, ddq_arr) like _sample_path()."""
        tr = path.timeRange()
        q0 = self._extract_active_q(path.eval(tr.first)[0])
        q1 = self._extract_active_q(path.eval(tr.second)[0])
        T0, T1 = self._fk_ee(q0), self._fk_ee(q1)
        dist = float(np.linalg.norm(T1.translation - T0.translation))
        dR = pin.log3(T0.rotation.T @ T1.rotation)
        s = _s_curve_profile(dist, INSERT_LIN_VEL, INSERT_LIN_ACC, INSERT_LIN_JERK, DT)

        q_list = [q0]
        worst = 0.0
        q = q0.copy()
        for si in s[1:]:
            T = pin.SE3(
                T0.rotation @ pin.exp3(dR * si),
                (1.0 - si) * T0.translation + si * T1.translation,
            )
            q = self._ik_ee(T, q, q_ref=(1.0 - si) * q0 + si * q1)
            worst = max(
                worst, float(np.linalg.norm(self._fk_ee(q).translation - T.translation))
            )
            q_list.append(q)
        q_arr = np.array(q_list)

        n = len(q_arr)
        dq_arr = np.zeros_like(q_arr)
        ddq_arr = np.zeros_like(q_arr)
        if n > 1:
            dq_arr[:-1] = np.diff(q_arr, axis=0) / DT  # dq[-1] = 0: rest at the end
            ddq_arr[:-1] = np.diff(dq_arr, axis=0) / DT
        print(
            f"    linear: {dist * 1e3:.1f} mm, rot {np.rad2deg(np.linalg.norm(dR)):.1f} deg, "
            f"{(n - 1) * DT:.2f}s, max line error {worst * 1e3:.2f} mm, "
            f"end joint dev {np.rad2deg(np.abs(q_arr[-1] - q1).max()):.2f} deg"
        )
        return q_arr, dq_arr, ddq_arr

    def _build_msg(self, q, dq, ddq, msg_id, weights: dict, force: float = 0.0):
        """Build one MpcInput with the given cost weights (one STAGE_WEIGHTS
        entry, or a blend of two — see _append_weight_blend()). The tool-tip
        target is always FK(q), so the joint-space reference and the
        Cartesian target are always consistent.

        force: desired contact force (N) along the tool's pushing axis, > 0 =
        into the part. Tracked only where weights["w_force"] is non-zero."""
        msg = MpcInput()
        msg.id = msg_id
        msg.q = q.tolist()
        msg.qdot = dq.tolist()
        msg.qddot = ddq.tolist()
        msg.robot_effort = np.zeros(7).tolist()
        msg.w_q = weights["w_q"].tolist()
        msg.w_qdot = weights["w_qdot"].tolist()
        msg.w_qddot = weights["w_qddot"].tolist()
        msg.w_robot_effort = weights["w_robot_effort"].tolist()
        msg.w_collision_avoidance = float(weights["w_collision_avoidance"])
        msg.w_nullspace_pos = float(weights["w_nullspace_pos"])

        T_ee = self._fk_ee(q)
        quat = pin.Quaternion(T_ee.rotation)
        ee_input = MpcEEInput()
        ee_input.frame_id = "gripper_right_tool_holder"
        ee_input.pose.position.x = float(T_ee.translation[0])
        ee_input.pose.position.y = float(T_ee.translation[1])
        ee_input.pose.position.z = float(T_ee.translation[2])
        ee_input.pose.orientation.x = float(quat.x)
        ee_input.pose.orientation.y = float(quat.y)
        ee_input.pose.orientation.z = float(quat.z)
        ee_input.pose.orientation.w = float(quat.w)
        ee_input.w_pose = weights["w_pose"].tolist()

        # Force reference on the contact frame (DAMSoftContactAugmentedFwdDynamics
        # also asserts forces[frame_id] exists on every point). Expressed in
        # the contact frame itself (ocp cost_ref: LOCAL, 1D along local z) —
        # NOT world-rotated like the Panda's T_final * f, which used
        # LOCAL_WORLD_ALIGNED. Negated as in the Panda demo: the OCP's force
        # state is -f_measured (agimus_controller _CONTACT_FORCE_SIGN), so a
        # push into the part is a negative z force.
        force_input = MpcEEInput()
        force_input.frame_id = FORCE_FRAME_ID
        force_input.pose.orientation.w = 1.0  # valid unit quat (mocap_mpc_corrector)
        force_input.force.force.z = -float(force)
        force_input.w_force = weights["w_force"].tolist()
        msg.ee_inputs = [ee_input, force_input]
        return msg

    @staticmethod
    def _weights_from_msg(msg) -> dict:
        """Inverse of _build_msg's weight fields — the weights an already
        built/published MpcInput carries."""
        return {
            "w_q": np.array(msg.w_q, dtype=float),
            "w_qdot": np.array(msg.w_qdot, dtype=float),
            "w_qddot": np.array(msg.w_qddot, dtype=float),
            "w_robot_effort": np.array(msg.w_robot_effort, dtype=float),
            "w_collision_avoidance": float(msg.w_collision_avoidance),
            "w_nullspace_pos": float(msg.w_nullspace_pos),
            "w_pose": np.array(msg.ee_inputs[0].w_pose, dtype=float),
            "w_force": np.array(msg.ee_inputs[1].w_force, dtype=float),
        }

    def _append_weight_blend(
        self, msgs: list, idx: int, q_hold, w_from: dict, w_to: dict, label: str
    ) -> int:
        """Gain scheduling between two stages, as in the Panda demo's
        _insert_sequence_to_buffer(): hold the robot still at q_hold (zero
        dq / ddq) for WEIGHT_INTERP_TIME while the cost weights blend
        linearly from w_from to w_to. The next stage then starts at exactly
        w_to (alpha = 1 is not emitted here).

        Skipped (returns idx unchanged) when there is nothing to blend from
        (w_from None) or the two weight sets are identical — so stages left
        equal in the yaml cost no extra time."""
        if w_from is None or _weights_equal(w_from, w_to):
            return idx
        n = int(np.ceil(WEIGHT_INTERP_TIME / DT))
        if n <= 0:
            return idx
        q_hold = np.array(q_hold, dtype=float)
        zero = np.zeros_like(q_hold)
        for i in range(n):
            w = _interpolate_weights(w_from, w_to, i / n)
            msgs.append(self._build_msg(q_hold, zero, zero, idx, w))
            idx += 1
        print(f"  weight blend -> {label}: {n} waypoints ({n * DT:.2f}s, robot holds)")
        return idx

    def _append_metal_deburring(self, msgs: list, idx: int, weights: dict) -> int:
        """deburring_motion stage after the linear insertion — port of the
        Panda MetalDeburringPathGenerator.get_path() force profile (see the
        METAL comment block at module top), with the arm held stationary at
        qg (no tool-joint sweep). Force reference is along the tool axis,
        > 0 = into the part."""
        m = METAL
        q_g = np.array(msgs[-1].q)
        zero = np.zeros(7)
        f_pos, f_deb = m["positioning_force"], m["deburring_force"]
        r_up, r_down = m["force_rate_up"], m["force_rate_down"]
        n_pos = ceil(m["positioning_time"] / DT)
        n_deb = ceil(m["deburring_time"] / DT)
        n_unload = ceil(f_pos / r_down / DT)
        forces = np.concatenate(
            [
                _metal_force_ramp(0.0, f_pos, f_pos, n_pos, r_up, r_down),
                _metal_force_ramp(f_pos, f_deb, f_pos, n_deb, r_up, r_down),
                f_pos - r_down * np.arange(n_unload) * DT,
            ]
        )
        for f in forces:
            msgs.append(self._build_msg(q_g, zero, zero, idx, weights, f))
            idx += 1

        if not np.any(weights["w_force"]):
            print(
                "    WARNING: deburring_motion w_desired_force is zero — "
                "force reference not tracked."
            )
        print(
            f"  metal deburring (stationary at qg): {len(forces)} wp "
            f"({len(forces) * DT:.1f}s) = positioning {n_pos * DT:.1f}s + "
            f"deburring {n_deb * DT:.1f}s + unload {n_unload * DT:.1f}s, "
            f"force up to {f_deb:g} N"
        )
        return idx

    # Max joint jump allowed between the end of one leg's reference and the
    # start of the next. Anything above this is published as a step that the
    # MPC chases at full speed — refuse instead.
    MAX_LEG_JUMP_RAD = 0.01

    def _check_leg_continuity(self, msgs: list, q_arr, label: str) -> None:
        """Refuse a reference that jumps between legs. Typical causes: a
        reversed leg built from a stale forward leg (p2 replanned by
        correct_alignment_from_mocap() without update_reversals() -> p3
        still retracts from the OLD qg), or a path whose start isn't where
        the previous one ended."""
        if not msgs:
            return
        q_prev = np.array(msgs[-1].q)
        jump = np.abs(np.asarray(q_arr[0]) - q_prev)
        if jump.max() > self.MAX_LEG_JUMP_RAD:
            d_ee = np.linalg.norm(
                self._fk_ee(np.asarray(q_arr[0])).translation
                - self._fk_ee(q_prev).translation
            )
            raise RuntimeError(
                f"{label} starts {np.rad2deg(jump.max()):.2f} deg "
                f"(joint {int(jump.argmax()) + 1}) / {d_ee * 1e3:.1f} mm (tool) away "
                f"from where the previous leg ends — the MPC would jump there at "
                f"full speed. If p2 was replanned (correct_alignment_from_mocap), "
                f"call o.update_reversals() first. Nothing was published."
            )

    def _print_leg_speed(self, q_arr, label: str) -> None:
        """Peak joint / tool speed of a leg's reference, to spot a leg that
        is played back faster than intended."""
        q_arr = np.asarray(q_arr)
        if len(q_arr) < 2:
            return
        dq = np.abs(np.diff(q_arr, axis=0)).max(axis=0) / DT
        p = np.array([self._fk_ee(q).translation for q in q_arr])
        v_ee = np.linalg.norm(np.diff(p, axis=0), axis=1) / DT
        print(
            f"    {label} reference: peak tool speed {v_ee.max():.3f} m/s, "
            f"peak joint speed {dq.max():.3f} rad/s (joint {int(dq.argmax()) + 1}), "
            f"{(len(q_arr) - 1) * DT:.2f}s"
        )

    def _build_messages(self, paths: list, n_hold: int = 200) -> list:
        """
        paths : list of (path, label, stage) tuples to concatenate; stage is
                a WEIGHT_STAGES key selecting that leg's cost weights.
        n_hold: number of hold waypoints appended at the end.

        Gain scheduling: before each leg whose stage weights differ from the
        weights currently in force, _append_weight_blend() inserts a
        stationary blend, held at the leg's first configuration (= where the
        previous leg / previous run ended). "Currently in force" carries over
        between execute() calls (self._last_weights = the last MpcInput
        actually published), so a staged run — execute([p1]), then
        execute([p1_correction, p2, ...]) — blends from where the previous
        run left the MPC.
        """
        msgs = []
        idx = 0
        w_cur = self._last_weights
        # {index of the first message published after the command: speed}
        self._spindle_events = {}
        for path, label, stage in paths:
            w_stage = STAGE_WEIGHTS[stage]
            if stage == STAGE_INSERT and INSERTION_MODE == "linear":
                q_arr, dq_arr, ddq_arr = self._sample_linear(path)
            else:
                q_arr, dq_arr, ddq_arr = self._sample_path(path)
            self._check_leg_continuity(msgs, q_arr, label)
            self._print_leg_speed(q_arr, label)
            idx = self._append_weight_blend(msgs, idx, q_arr[0], w_cur, w_stage, stage)
            w_cur = w_stage
            print(f"  {label} [{stage}]: {len(q_arr)} waypoints")
            for q, dq, ddq in zip(q_arr, dq_arr, ddq_arr):
                msgs.append(self._build_msg(q, dq, ddq, idx, w_stage))
                idx += 1
            if "insertion" in label:
                w_contact = dict(STAGE_WEIGHTS[STAGE_CONTACT])
                if METAL["w_force"] is not None:  # per-hole force weight
                    w_contact["w_force"] = METAL["w_force"]
                # Spindle on from the start of the stage (the stationary weight
                # blend doubles as spin-up time), off once the force is unloaded.
                if SPINDLE["enabled"]:
                    self._spindle_events[len(msgs)] = SPINDLE["speed"]
                idx = self._append_weight_blend(
                    msgs, idx, msgs[-1].q, w_cur, w_contact, STAGE_CONTACT
                )
                w_cur = w_contact
                idx = self._append_metal_deburring(msgs, idx, w_contact)
                if SPINDLE["enabled"]:
                    self._spindle_events[len(msgs)] = 0.0
        q_final = np.array(msgs[-1].q)
        zero = np.zeros_like(q_final)
        for _ in range(n_hold):
            msgs.append(self._build_msg(q_final, zero, zero, idx, w_cur))
            idx += 1
        print(f"  {len(msgs)} MpcInput messages total ({n_hold} hold points appended).")
        return msgs

    # ── Execution ─────────────────────────────────────────────────────────────

    def _start_bag(self, tag: str = ""):
        """Spawn `ros2 bag record` for RECORD_TOPICS, scoped to one execute()
        call. Best-effort: returns None (and never raises) if `ros2` is
        missing or the recorder fails to start, so a run is never blocked."""
        if shutil.which("ros2") is None:
            print("  record: `ros2` not on PATH — skipping bag.")
            return None
        stamp = time.strftime("%Y%m%d_%H%M%S")
        out = os.path.join(_RUNS_DIR, f"{stamp}_{tag}" if tag else stamp)
        os.makedirs(_RUNS_DIR, exist_ok=True)
        proc = subprocess.Popen(
            ["ros2", "bag", "record", "-o", out, *RECORD_TOPICS],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        time.sleep(1.0)  # let discovery + subscriptions settle before publishing
        if proc.poll() is not None:
            print("  record: `ros2 bag record` exited immediately — skipping bag.")
            return None
        print(f"  record: {out}")
        return proc, out

    def _stop_bag(self, handle) -> None:
        if handle is None:
            return
        proc, out = handle
        time.sleep(1.5)  # let the last sensor/force/control messages land
        proc.send_signal(signal.SIGINT)  # ros2 bag finalises the DB on SIGINT
        try:
            proc.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            proc.kill()
        print(f"  record: wrote {out}")
        print(f"  plot:   python3 {_PLOT_SCRIPT} {out}")

    def execute(self, paths=None, record=None, record_linger=None):
        """
        Sample and publish MpcInput messages to the controller.

        paths  : list of Path objects to execute in sequence.
                 Defaults to [p1, p2, p3, p4].
        record : True (or a str tag) wraps the run in a `ros2 bag record` of
                 RECORD_TOPICS under plot/runs/<timestamp>[_tag]/ — feeds
                 plot/plot_force_profile.py directly, no second terminal.
                 None (default) falls back to self.record.
        record_linger : seconds to keep recording after the trajectory is
                 done publishing, before stopping the bag (Ctrl-C ends it
                 early). Use it to capture a manual disturbance right after
                 the motion. None (default) falls back to self.record_linger.
        """
        if self.p1 is None:
            print("No path available — run plan() first.")
            return

        # (label, weight stage) per known leg — the Panda demo's split:
        # free-space legs follow_joint_trajectory, in/out of the hole
        # insert_retract_tool (the metal deburring after p2 is deburring_motion).
        _legs = {}
        for attr, label, stage in (
            ("p1", "p1 (approach)", STAGE_FREE),
            ("p1_correction", "p1_correction (realign)", STAGE_FREE),
            ("p2", "p2 (insertion)", STAGE_INSERT),
            ("p3", "p3 (retraction)", STAGE_INSERT),
            (
                "p1_correction_reverse",
                "p1_correction_reverse (undo realign)",
                STAGE_FREE,
            ),
            ("p4", "p4 (retreat)", STAGE_FREE),
        ):
            p = getattr(self, attr, None)
            if p is not None:
                _legs[id(p)] = (label, stage)
        if paths is None:
            paths = [self.p1, self.p2, self.p3, self.p4]
        named = []
        for i, p in enumerate(paths):
            label, stage = _legs.get(id(p), (f"path_{i + 1}", STAGE_FREE))
            named.append((p, label, stage))

        _reload_weights()  # pick up edits to hpp_orchestrator_params.yaml without a restart
        _reload_insertion()
        _reload_metal()
        _reload_spindle()
        print("Sampling trajectories …")
        self._messages = self._build_messages(named)

        if self._ros_node is None:
            self._ros_node = _TrajectoryPublisherNode(self._messages)
        else:
            self._ros_node._messages = self._messages
            self._ros_node._idx = 0
            self._ros_node._done = False

        do_record = self.record if record is None else record
        tag = do_record if isinstance(do_record, str) else ""
        bag = self._start_bag(tag) if do_record else None

        print("Publishing trajectory …")
        # Explicit deadline loop: publish one point every DT of *wall* time.
        # perf_counter accumulator so slightly-long iterations self-correct and
        # the average rate stays at 1/DT (the rclpy-timer version drifted to
        # ~half rate — see _TrajectoryPublisherNode docstring).
        period = DT
        next_t = time.perf_counter()
        late = 0
        spindle_on = False
        if self._spindle_events:
            self._spindle_publisher()
        try:
            while not self._ros_node._done:
                speed = self._spindle_events.get(self._ros_node._idx)
                if speed is not None:
                    self.set_spindle_speed(speed)
                    spindle_on = speed != 0.0
                self._ros_node._publish_next()
                rclpy.spin_once(self._ros_node, timeout_sec=0.0)
                next_t += period
                slack = next_t - time.perf_counter()
                if slack > 0:
                    time.sleep(slack)
                else:
                    late += 1
                    next_t = time.perf_counter()  # fell behind, resync
        except KeyboardInterrupt:
            print("\nExecution interrupted.")
        else:
            linger = self.record_linger if record_linger is None else record_linger
            if bag is not None and linger > 0:
                print(
                    f"  record: trajectory done — still recording {linger:.0f}s "
                    f"(Ctrl-C to stop now)."
                )
                try:
                    time.sleep(linger)
                except KeyboardInterrupt:
                    print("\n  record: linger stopped early.")
        finally:
            if spindle_on:  # interrupted mid-deburring: never leave it spinning
                self.set_spindle_speed(0.0)
            # Weights the MPC is left holding (also right after a Ctrl-C) —
            # the blend start for the next execute().
            n_sent = self._ros_node._idx
            if n_sent > 0:
                self._last_weights = self._weights_from_msg(self._messages[n_sent - 1])
            if late:
                print(f"  publish loop fell behind on {late} iteration(s)")
            self._stop_bag(bag)

    # ── Pose comparison ───────────────────────────────────────────────────────

    @staticmethod
    def _read_arm_from_dynamic(djs_msg, side: str) -> np.ndarray:
        """Extract arm joint positions from a DynamicJointState message.

        Prefers absolute_position (output shaft encoder); falls back to
        position (motor encoder) if absolute_position is unavailable.
        """
        result = np.zeros(7)
        for i in range(1, 8):
            name = f"arm_{side}_{i}_joint"
            for j, jname in enumerate(djs_msg.joint_names):
                if jname == name:
                    iv = djs_msg.interface_values[j]
                    imap = dict(zip(iv.interface_names, iv.values))
                    result[i - 1] = imap.get(
                        "absolute_position", imap.get("position", 0.0)
                    )
                    break
        return result

    def _read_robot_config(self, timeout: float = 5.0):
        """Return a full HPP config vector from the current robot joint states.

        Uses absolute_position (output shaft encoder) via
        _read_arm_from_dynamic(), falling back to position (motor encoder)
        if absolute_position is unavailable for a joint.
        """
        _own_node = False
        if self._ros_node is None:
            self._ros_node = rclpy.create_node("hpp_read_config_node")
            _own_node = True

        djs_state = [None]
        sub = self._ros_node.create_subscription(
            DynamicJointState,
            "/joint_torque_state_broadcaster/dynamic_joint_states",
            lambda m: djs_state.__setitem__(0, m),
            10,
        )

        deadline = time.time() + timeout
        while time.time() < deadline:
            rclpy.spin_once(self._ros_node, timeout_sec=0.1)
            if djs_state[0] is not None:
                break
        self._ros_node.destroy_subscription(sub)

        if _own_node:
            self._ros_node.destroy_node()
            self._ros_node = None

        if djs_state[0] is None:
            raise RuntimeError("Timeout reading robot state from dynamic_joint_states.")

        q = pin.neutral(self.model).copy()
        ri = self._right_arm_idx
        q[ri : ri + 7] = self._read_arm_from_dynamic(djs_state[0], "right")
        return q

    def compare_pose(self, q_ref=None, timeout: float = 5.0):
        """
        Compare a reference configuration with the current robot state,
        at the gripper_right_tool_holder frame.

        q_ref : HPP Path object, full config vector, or None (defaults to qg).
                Examples:
                  o.compare_pose()      # vs qg (insertion goal)
                  o.compare_pose(o.p1)  # vs end of p1
        """
        if self._ros_node is None:
            print("No ROS node available — run execute() first.")
            return
        if q_ref is None:
            if self.qg is None:
                print("No qg available — run plan() first.")
                return
            q_ref = np.array(self.qg)
        elif hasattr(q_ref, "timeRange"):
            q_ref = np.array(q_ref.eval(q_ref.timeRange().second)[0])

        print("Reading current robot state …")
        try:
            q_actual = self._read_robot_config(timeout)
        except RuntimeError as e:
            print(f"compare_pose: {e}")
            return

        data_ref = self.model.createData()
        data_act = self.model.createData()
        pin.forwardKinematics(self.model, data_ref, q_ref)
        pin.updateFramePlacements(self.model, data_ref)
        pin.forwardKinematics(self.model, data_act, q_actual)
        pin.updateFramePlacements(self.model, data_act)

        T_ref = data_ref.oMf[self._ee_frame_id]
        T_act = data_act.oMf[self._ee_frame_id]
        delta = T_ref.inverse() * T_act
        pos_err_mm = np.linalg.norm(delta.translation) * 1000.0
        rot_err_deg = np.degrees(np.linalg.norm(pin.log3(delta.rotation)))

        ri = self._right_arm_idx
        print(f"\n{'=' * 58}")
        print("  Pose comparison  (reference vs actual robot state)")
        print(f"{'=' * 58}")
        print(f"  EE planned [m] : {np.round(T_ref.translation, 4)}")
        print(f"  EE actual  [m] : {np.round(T_act.translation, 4)}")
        print(f"  Position error : {pos_err_mm:.1f} mm")
        print(f"  Rotation error : {rot_err_deg:.2f} °")
        print("\n  Per-joint error — right arm [rad / °]:")
        for i in range(7):
            e = q_ref[ri + i] - q_actual[ri + i]
            print(
                f"    arm_right_{i + 1}_joint : {e:+.4f} rad  ({np.degrees(e):+.2f}°)"
            )
        print(f"{'=' * 58}\n")

    # ── Visualisation ─────────────────────────────────────────────────────────

    def init_viewer(self, open: bool = True):
        from pyhpp_viser import Viewer

        self._viewer = Viewer(self.robot)
        self._viewer.initViewer(open=open, loadModel=True)
        self._viewer.setProblem(self.problem)
        self._viewer.setGraph(self.graph)
        self._viewer(self.q_init)
        print("Viser viewer ready.  Use o.view(q) or o.play(path).")

    def view(self, q=None):
        if not hasattr(self, "_viewer"):
            self.init_viewer()
        q = np.array(q) if q is not None else self.q_init
        self._viewer(q)
        pin.forwardKinematics(self.model, self._pin_data, q)
        pin.updateFramePlacements(self.model, self._pin_data)
        T = self._pin_data.oMf[self._ee_frame_id]
        rpy = pin.rpy.matrixToRpy(T.rotation)
        print(f"EE position (xyz) [m]: {np.round(T.translation, 4).tolist()}")
        print(f"EE rotation (rpy) [°]: {np.round(np.degrees(rpy), 1).tolist()}")

    def play(self, path, n=100, dt=0.05):
        """Play a path in Viser by sampling n configurations."""
        import time as _time

        if not hasattr(self, "_viewer"):
            self.init_viewer()
        try:
            self._viewer.loadPath(path)
        except Exception:
            pass
        t0 = path.timeRange().first
        tf = path.timeRange().second
        for i in range(n):
            t = t0 + i * (tf - t0) / (n - 1)
            q = path.eval(t)[0]
            self._viewer(q)
            _time.sleep(dt)

    # ── Robot state sync ──────────────────────────────────────────────────────

    def sync_from_robot(self, timeout: float = 5.0):
        """Update q_init from the current robot joint state (arm only).

        Uses absolute_position (output shaft encoder) via
        _read_arm_from_dynamic(), falling back to position (motor encoder)
        if absolute_position is unavailable for a joint.
        """
        if self._ros_node is None:
            self._ros_node = rclpy.create_node("hpp_sync_node")
            _own_node = True
        else:
            _own_node = False

        djs_state = [None]
        sub = self._ros_node.create_subscription(
            DynamicJointState,
            "/joint_torque_state_broadcaster/dynamic_joint_states",
            lambda msg: djs_state.__setitem__(0, msg),
            10,
        )

        deadline = time.time() + timeout
        while time.time() < deadline:
            rclpy.spin_once(self._ros_node, timeout_sec=0.1)
            if djs_state[0] is not None:
                break

        self._ros_node.destroy_subscription(sub)
        if _own_node:
            self._ros_node.destroy_node()
            self._ros_node = None

        if djs_state[0] is None:
            print("sync_from_robot: timeout — could not receive dynamic_joint_states")
            return

        ri = self._right_arm_idx
        li = self._left_arm_idx

        right_arm = self._read_arm_from_dynamic(djs_state[0], "right")
        left_arm = self._read_arm_from_dynamic(djs_state[0], "left")
        self.q_init[ri : ri + 7] = right_arm
        self.q_init[li : li + 7] = left_arm

        self._left_arm_lock_values = left_arm.tolist()
        print("  Rebuilding constraint graph with synced left arm …")
        self._setup_graph()

        print(
            f"sync_from_robot: "
            f"right_arm={np.round(right_arm, 3).tolist()}  "
            f"left_arm={np.round(left_arm, 3).tolist()}"
        )

    # ── Pylone pose update ────────────────────────────────────────────────────

    def reload_pylone_pose(self) -> None:
        """Read pylone pose from config/pylone_pose.yaml and update q_init."""
        if not os.path.exists(_PYLONE_POSE_FILE):
            print(f"No pylone pose file found at {_PYLONE_POSE_FILE}.")
            print("Run scripts/localize_pylone.py first.")
            return
        with open(_PYLONE_POSE_FILE) as f:
            cfg = yaml.safe_load(f)
        t = [cfg["pylone_x"], cfg["pylone_y"], cfg["pylone_z"]]
        q = cfg.get("pylone_quat", [0.0, 0.0, 0.0, 1.0])
        self.update_pylone_pose(t, q)

    def update_pylone_pose(self, t: list, q: list = None) -> None:
        """Update pylone pose in q_init and display in Viser if open.

        t: [x, y, z] in base_link frame
        q: [qx, qy, qz, qw] orientation (default: identity)
        """
        t = np.array(t)
        q = np.array(q) if q is not None else np.array([0.0, 0.0, 0.0, 1.0])
        self._set_pylone_bounds(t[0], t[1], t[2])
        pi = self._pylone_idx
        self.q_init[pi : pi + 3] = t
        self.q_init[pi + 3 : pi + 7] = q
        if hasattr(self, "_viewer"):
            self._viewer(self.q_init)
        print(
            f"Pylone pose updated: t={np.round(t, 4).tolist()}, q={np.round(q, 4).tolist()}."
        )
        if not hasattr(self, "_viewer"):
            print("Call o.init_viewer() to visualize.")

    # ── Mocap (Qualisys) ─────────────────────────────────────────────────────

    _QUALISYS_IP = "140.93.1.100"
    _MOCAP_BODIES = {"pylone": 0, "tiago_endEffector": 2, "tiago_base": 1}
    _MOCAP_BASE_IDX = 2  # tiago_base = reference frame
    _MOCAP_EE_IDX = 1  # tiago_endEffector local index
    _MOCAP_PYL_IDX = 0  # pylone local index

    def connect_mocap(self, ip: str = _QUALISYS_IP) -> None:
        """Start the Qualisys mocap subprocess.  Call this once before
        compare_mocap() or localize_pylone_from_mocap()."""
        _scripts_dir = os.path.join(_PKG_DIR, "scripts")
        if _scripts_dir not in sys.path:
            sys.path.insert(0, _scripts_dir)
        from qualisys import QualisysClient  # noqa: PLC0415

        self._qc = QualisysClient(ip=ip, bodies=self._MOCAP_BODIES)
        time.sleep(1.0)  # let the subprocess receive its first packet
        print(f"Mocap connected to {ip}.")

    def disconnect_mocap(self) -> None:
        """Stop the Qualisys subprocess."""
        if hasattr(self, "_qc"):
            self._qc.stop()
            del self._qc
            print("Mocap disconnected.")

    def _mocap_se3(self, idx: int) -> pin.SE3:
        """Return pinocchio SE3 for Qualisys body index *idx*."""
        pos = self._qc.getPositions()[idx]  # (3,) in metres
        quat = self._qc.getOrientationQuats()[idx]  # (4,) [qx qy qz qw]
        return pin.XYZQUATToSE3(np.concatenate([pos, quat]))

    def compare_mocap(self, timeout: float = 5.0) -> None:
        """Compare mocap poses vs robot FK, relative to base_footprint / tiago_base.

        Prints position error (mm) and rotation error (deg) for:
          • end effector  (tiago_endEffector  ↔  gripper_right_tool_holder)
          • pylone        (mocap measurement  ↔  last localized pose in q_init)

        Requires connect_mocap(). Creates a temporary ROS node if needed.
        """
        if not hasattr(self, "_qc"):
            print("No mocap client — call connect_mocap() first.")
            return

        print("Reading current robot joint state …")
        try:
            q_actual = self._read_robot_config(timeout)
        except RuntimeError as e:
            print(f"compare_mocap: {e}")
            return

        # ── Mocap relative poses (w.r.t. tiago_base) ──────────────────────
        T_mocap_base = self._mocap_se3(self._MOCAP_BASE_IDX)
        T_rel_ee_mocap = T_mocap_base.inverse() * self._mocap_se3(
            self._MOCAP_EE_IDX
        )  # tiago_endEffector
        T_rel_pyl_mocap = T_mocap_base.inverse() * self._mocap_se3(
            self._MOCAP_PYL_IDX
        )  # pylone

        # ── Robot poses ────────────────────────────────────────────────────
        T_rel_ee_robot = self._fk_ee(self._extract_active_q(q_actual))

        pi = self._pylone_idx
        T_rel_pyl_robot = pin.XYZQUATToSE3(
            np.concatenate([self.q_init[pi : pi + 3], self.q_init[pi + 3 : pi + 7]])
        )

        # ── Helpers ────────────────────────────────────────────────────────
        def _breakdown(T_a: pin.SE3, T_b: pin.SE3):
            """Return signed per-axis errors: (dt_mm[3], drpy_deg[3])."""
            delta = T_a.inverse() * T_b
            dt_mm = delta.translation * 1e3  # [dx, dy, dz] mm
            drpy = np.degrees(pin.utils.matrixToRpy(delta.rotation))  # [dr, dp, dy] deg
            return dt_mm, drpy

        def _print_body(label: str, T_mocap: pin.SE3, T_robot: pin.SE3) -> None:
            t_m = T_mocap.translation
            t_r = T_robot.translation
            rpy_m = np.degrees(pin.utils.matrixToRpy(T_mocap.rotation))
            rpy_r = np.degrees(pin.utils.matrixToRpy(T_robot.rotation))
            dt_mm, drpy = _breakdown(T_mocap, T_robot)
            norm_t = np.linalg.norm(dt_mm)
            norm_r = np.linalg.norm(drpy)
            flag = "✓" if norm_t < 20 and norm_r < 5 else "!"

            print(f"\n  {label}")
            print(f"  {'':4s}{'':12s}  {'x':>9s}  {'y':>9s}  {'z':>9s}")
            print(
                f"  {'':4s}{'mocap [m]':12s}  {t_m[0]:>+9.4f}  {t_m[1]:>+9.4f}  {t_m[2]:>+9.4f}"
            )
            print(
                f"  {'':4s}{'robot [m]':12s}  {t_r[0]:>+9.4f}  {t_r[1]:>+9.4f}  {t_r[2]:>+9.4f}"
            )
            print(
                f"  {'':4s}{'Δ [mm]':12s}  {dt_mm[0]:>+9.2f}  {dt_mm[1]:>+9.2f}  {dt_mm[2]:>+9.2f}  (|Δ|={norm_t:.1f} mm)  {flag}"
            )
            print("")
            print(f"  {'':4s}{'':12s}  {'roll':>9s}  {'pitch':>9s}  {'yaw':>9s}")
            print(
                f"  {'':4s}{'mocap [°]':12s}  {rpy_m[0]:>+9.2f}  {rpy_m[1]:>+9.2f}  {rpy_m[2]:>+9.2f}"
            )
            print(
                f"  {'':4s}{'robot [°]':12s}  {rpy_r[0]:>+9.2f}  {rpy_r[1]:>+9.2f}  {rpy_r[2]:>+9.2f}"
            )
            print(
                f"  {'':4s}{'Δ [°]':12s}  {drpy[0]:>+9.2f}  {drpy[1]:>+9.2f}  {drpy[2]:>+9.2f}  (|Δ|={norm_r:.2f}°)  {flag}"
            )

        print(f"\n{'=' * 66}")
        print("  Mocap vs Robot — poses relative to base_footprint / tiago_base")
        print(f"{'=' * 66}")
        _print_body(
            "End effector  (tiago_endEffector ↔ gripper_right_tool_holder)",
            T_rel_ee_mocap,
            T_rel_ee_robot,
        )
        print(f"\n  {'-' * 62}")
        _print_body(
            "Pylone  (mocap ↔ pose localisée)",
            T_rel_pyl_mocap,
            T_rel_pyl_robot,
        )
        print(f"\n{'=' * 66}\n")

    def update_mocap_frames(self) -> None:
        """Display mocap frames for EE and pylone in the Viser viewer.

        On the first call, creates two coordinate-axis frames in the scene:
          • ``mocap/ee``     — tiago_endEffector pose relative to tiago_base
          • ``mocap/pylone`` — pylone pose relative to tiago_base

        Both are expressed in the HPP world frame (= robot base_link frame),
        so they can be compared directly with the corresponding robot FK frames.

        Call repeatedly from a notebook loop to refresh the display::

            while True:
                o.update_mocap_frames()
                time.sleep(0.1)

        Requires :meth:`connect_mocap` and :meth:`init_viewer` to be called first.
        """
        if not hasattr(self, "_qc"):
            print("No mocap client — call connect_mocap() first.")
            return
        if not hasattr(self, "_viewer"):
            print("No viewer — call init_viewer() first.")
            return

        # ── Mocap relative poses (w.r.t. tiago_base) ──────────────────────
        T_base = self._mocap_se3(self._MOCAP_BASE_IDX)
        T_rel_ee = T_base.inverse() * self._mocap_se3(
            self._MOCAP_EE_IDX
        )  # tiago_endEffector
        T_rel_pyl = T_base.inverse() * self._mocap_se3(self._MOCAP_PYL_IDX)  # pylone

        def _se3_to_viser(T: pin.SE3):
            """Return (position, wxyz) arrays for a pinocchio SE3."""
            pos = T.translation
            # pinocchio .coeffs() → [qx, qy, qz, qw]; viser expects [qw, qx, qy, qz]
            wxyz = pin.Quaternion(T.rotation).coeffs()[[3, 0, 1, 2]]
            return pos, wxyz

        viser_server = self._viewer.viewer  # viser.ViserServer

        # ── Create axis frames once ────────────────────────────────────────
        if not hasattr(self, "_mocap_viser_frames"):
            self._mocap_viser_frames = {
                "ee": viser_server.scene.add_frame(
                    "mocap/ee",
                    show_axes=True,
                    axes_length=0.15,
                    axes_radius=0.006,
                ),
                "pylone": viser_server.scene.add_frame(
                    "mocap/pylone",
                    show_axes=True,
                    axes_length=0.15,
                    axes_radius=0.006,
                ),
            }
            print("Mocap frames created: 'mocap/ee' and 'mocap/pylone'.")

        # ── Update poses ───────────────────────────────────────────────────
        pos, wxyz = _se3_to_viser(T_rel_ee)
        self._mocap_viser_frames["ee"].position = pos
        self._mocap_viser_frames["ee"].wxyz = wxyz

        pos, wxyz = _se3_to_viser(T_rel_pyl)
        self._mocap_viser_frames["pylone"].position = pos
        self._mocap_viser_frames["pylone"].wxyz = wxyz

    def localize_pylone_from_mocap(self) -> None:
        """Set the pylone pose in the orchestrator from the current mocap reading.

        Reads the mocap pose of 'pylone' relative to 'tiago_base', updates
        q_init and saves the result to config/pylone_pose.yaml.

        This is an alternative to the manual pointing procedure in
        scripts/localize_pylone.py.
        """
        if not hasattr(self, "_qc"):
            print("No mocap client — call connect_mocap() first.")
            return

        T_mocap_base = self._mocap_se3(self._MOCAP_BASE_IDX)
        T_mocap_pyl = self._mocap_se3(self._MOCAP_PYL_IDX)
        T_rel = T_mocap_base.inverse() * T_mocap_pyl

        t = T_rel.translation.tolist()
        qpin = pin.Quaternion(T_rel.rotation)
        q = [float(qpin.x), float(qpin.y), float(qpin.z), float(qpin.w)]

        self.update_pylone_pose(t, q)

        result = {
            "pylone_x": round(t[0], 4),
            "pylone_y": round(t[1], 4),
            "pylone_z": round(t[2], 4),
            "pylone_quat": [round(v, 6) for v in q],
        }
        with open(_PYLONE_POSE_FILE, "w") as _f:
            yaml.dump(result, _f, default_flow_style=False)
        print(f"Pylone pose saved to {_PYLONE_POSE_FILE}")

    # ── Controller activation ─────────────────────────────────────────────────

    def _switch_controllers(self, activate, deactivate, timeout: float = 5.0) -> bool:
        """controller_manager SwitchController service call (the API behind
        `ros2 control switch_controllers`), STRICT: all or nothing."""
        node = self._ensure_ros_node()
        cli = node.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )
        try:
            if not cli.wait_for_service(timeout_sec=timeout):
                print("  /controller_manager/switch_controller not available.")
                return False
            req = SwitchController.Request()
            req.activate_controllers = list(activate)
            req.deactivate_controllers = list(deactivate)
            req.strictness = SwitchController.Request.STRICT
            req.activate_asap = True
            req.timeout.sec = int(timeout)
            fut = cli.call_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout + 1.0)
            if not fut.done() or fut.result() is None:
                print(f"  switch_controllers timed out (+{activate} -{deactivate}).")
                return False
            if not fut.result().ok:
                print(f"  switch_controllers rejected (+{activate} -{deactivate}).")
                return False
            return True
        finally:
            node.destroy_client(cli)

    def _ensure_ros_node(self) -> Node:
        if self._ros_node is None:
            self._ros_node = _TrajectoryPublisherNode([])
        return self._ros_node

    def activate_lfc(self) -> None:
        """Switch arm_right_controller → LFC + JSE, and the right tool to its
        velocity (spindle) controller. Call this when ready to move."""
        print("Activating LFC controllers …")
        if not self._switch_controllers(
            ["linear_feedback_controller", "joint_state_estimator"],
            ["arm_right_controller"],
        ):
            raise RuntimeError("Failed to activate the LFC controllers.")
        print("LFC controllers active.")
        self.activate_spindle()

    def deactivate_lfc(self) -> None:
        """Switch LFC + JSE → arm_right_controller (and the spindle back to the
        effort controller). Call this to return to position control."""
        self.deactivate_spindle()
        print("Deactivating LFC controllers …")
        if not self._switch_controllers(
            ["arm_right_controller"],
            ["linear_feedback_controller", "joint_state_estimator"],
        ):
            raise RuntimeError("Failed to deactivate the LFC controllers.")
        print("arm_right_controller active.")

    # ── Spindle ───────────────────────────────────────────────────────────────

    def activate_spindle(self) -> bool:
        """Switch spindle.effort_controller → spindle.controller (velocity).
        Called by activate_lfc(); a failure only warns (the arm still runs)."""
        _reload_spindle()
        if not SPINDLE["enabled"]:
            return False
        ok = self._switch_controllers(
            [SPINDLE["controller"]], [SPINDLE["effort_controller"]]
        )
        print(
            f"Spindle controller {SPINDLE['controller']} active."
            if ok
            else f"WARNING: could not activate {SPINDLE['controller']} — spindle won't run."
        )
        return ok

    def deactivate_spindle(self) -> bool:
        """Stop the spindle, switch back to spindle.effort_controller."""
        _reload_spindle()
        if not SPINDLE["enabled"]:
            return False
        self.set_spindle_speed(0.0)
        return self._switch_controllers(
            [SPINDLE["effort_controller"]], [SPINDLE["controller"]]
        )

    def set_spindle_speed(self, speed: float = None) -> None:
        """Publish [speed] on /<spindle.controller>/commands (step, no ramp).
        speed=None → spindle.speed from the yaml. 0.0 stops it."""
        if speed is None:
            _reload_spindle()
            speed = SPINDLE["speed"]
        self._spindle_publisher().publish(Float64MultiArray(data=[float(speed)]))
        print(f"  spindle speed -> {float(speed):g}")

    def _spindle_publisher(self):
        """Publisher on /<spindle.controller>/commands, created once (execute()
        creates it before its timed loop, so no discovery wait mid-trajectory)."""
        node = self._ensure_ros_node()
        topic = f"/{SPINDLE['controller']}/commands"
        if self._spindle_pub is None or self._spindle_pub.topic_name != topic:
            if self._spindle_pub is not None:
                node.destroy_publisher(self._spindle_pub)
            self._spindle_pub = node.create_publisher(Float64MultiArray, topic, 10)
            # let the controller's subscription match before the first command
            t0 = time.time()
            while (
                self._spindle_pub.get_subscription_count() == 0
                and time.time() - t0 < 1.0
            ):
                time.sleep(0.05)
            if self._spindle_pub.get_subscription_count() == 0:
                print(
                    f"  WARNING: nobody subscribes to {topic} — is {SPINDLE['controller']} active?"
                )
        return self._spindle_pub

    def spindle_off(self) -> None:
        self.set_spindle_speed(0.0)

    # ── Combined ──────────────────────────────────────────────────────────────

    def plan_and_execute(self, max_attempts: int = 50):
        """Plan then immediately execute."""
        if self.plan(max_attempts=max_attempts):
            self.execute()
