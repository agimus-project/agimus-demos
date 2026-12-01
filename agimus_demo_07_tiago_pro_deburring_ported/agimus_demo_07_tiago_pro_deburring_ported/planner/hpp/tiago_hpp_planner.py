"""HPP planning for TIAGo Pro (fixed base, right arm) with the pyhpp API.

The model, constraint graph and planning code are reused from
agimus_demo_07_fixed_tiago_pro_deburring/hpp/orchestrator.py
(`_setup_model`, `_setup_graph`, `plan`). Changes compared to it:

* all handles listed by the user are registered in the graph (instead of one),
* every handle frame is composed with a fixed `handle_to_tool` rotation, so the
  conversion works for any hole (the fixed demo overwrote the rotation of its
  single handle with a hard-coded one),
* rotation around the tool axis is left free (the spindle is axisymmetric) and
  the tool joint (`arm_right_7_joint`, in `locked_joints`) is locked,
* the planner returns only the approach path (insertion and retraction are
  generated in Cartesian space, as in the Panda demo) and can also plan a
  free motion to an arbitrary arm configuration (tuck).
"""

import os
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin

from agimus_demo_07_tiago_pro_deburring_ported.env_paths import (
    setup_extra_python_paths,
)

setup_extra_python_paths()

from pyhpp.manipulation import Device, urdf  # noqa: E402
from pyhpp.manipulation import Graph, Problem, TransitionPlanner  # noqa: E402
from pyhpp.manipulation.constraint_graph_factory import (  # noqa: E402
    ConstraintGraphFactory,
)
from pyhpp.manipulation.security_margins import SecurityMargins  # noqa: E402
from pyhpp.constraints import ComparisonType, ComparisonTypes, LockedJoint  # noqa: E402
from pyhpp.core import RandomShortcut, SplineGradientBased_bezier3  # noqa: E402

# Collision geometry of the deburring tool, injected at the end effector (as in
# the fixed demo). The tool extends along -Z of gripper_right_tool_holder.
_TOOL_SNIPPET = (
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

FREE_LOOP_TRANSITION = "Loop | f"


def strip_sc_capsules(urdf_str: str) -> str:
    """Remove the '_link_sc' simplified capsules from the URDF.

    Those capsules are oversized on purpose for the soft collision avoidance of
    the MPC. HPP checks against the real link geometry instead.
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


class TiagoHPPPlanner:
    def __init__(
        self,
        robot_description: str,
        robot_srdf_path: str,
        object_urdf_path: str,
        object_srdf_path: str,
        ground_urdf_path: str,
        ground_srdf_path: str,
        robot_name: str,
        gripper_name: str,
        object_name: str,
        handles: list[str],
        handle_to_tool: pin.SE3,
        moving_joints: list[str],
        locked_joints: dict[str, float],
        security_margin: float,
        approach_tool_margin: float,
        max_attempts: int,
        max_iterations: int,
        shortcut_passes: int,
        logger=None,
    ) -> None:
        self._robot_name = robot_name
        self._gripper = f"{robot_name}/{gripper_name}"
        self._object_name = object_name
        self._handles = list(handles)
        self._handle_to_tool = handle_to_tool
        self._moving_joints = list(moving_joints)
        self._locked_joints = dict(locked_joints)
        self._security_margin = security_margin
        self._approach_tool_margin = approach_tool_margin
        self._max_attempts = max_attempts
        self._max_iterations = max_iterations
        self._shortcut_passes = shortcut_passes
        self._log = logger
        self._lock = threading.Lock()

        self._viewer = None
        self._viewer_thread = None
        self._viewer_path = None

        self._setup_model(
            robot_description,
            robot_srdf_path,
            object_urdf_path,
            object_srdf_path,
            ground_urdf_path,
            ground_srdf_path,
        )
        self._setup_graph()

    # ── Logging ──────────────────────────────────────────────────────────────

    def _info(self, msg: str) -> None:
        if self._log is not None:
            self._log.info(msg)
        else:
            print(msg, flush=True)

    # ── Model setup (fixed demo `_setup_model`) ──────────────────────────────

    def _setup_model(
        self,
        robot_description: str,
        robot_srdf_path: str,
        object_urdf_path: str,
        object_srdf_path: str,
        ground_urdf_path: str,
        ground_srdf_path: str,
    ) -> None:
        urdf_str = strip_sc_capsules(robot_description)
        urdf_str = urdf_str.replace("</robot>", _TOOL_SNIPPET + "\n</robot>")
        with tempfile.NamedTemporaryFile(
            suffix=".urdf", delete=False, mode="w"
        ) as tmp:
            tmp.write(urdf_str)
            tmp_name = tmp.name

        robot = Device(self._robot_name)
        try:
            # anchor = fixed base, only arm joints have DOF
            urdf.loadModel(
                robot,
                0,
                self._robot_name,
                "anchor",
                f"file://{tmp_name}",
                robot_srdf_path,
                pin.SE3.Identity(),
            )
        finally:
            os.unlink(tmp_name)
        urdf.loadModel(
            robot,
            0,
            "ground",
            "anchor",
            ground_urdf_path,
            ground_srdf_path,
            pin.SE3.Identity(),
        )
        urdf.loadModel(
            robot,
            0,
            self._object_name,
            "freeflyer",
            object_urdf_path,
            object_srdf_path,
            pin.SE3.Identity(),
        )

        self.robot = robot
        self.model = robot.model()

        all_handles = list(robot.handles().keys())
        prefix = f"{self._object_name}/"
        if self._handles == ["*"]:
            self._handles = sorted(
                h[len(prefix) :] for h in all_handles if h.startswith(prefix)
            )
        missing = [h for h in self._handles if f"{prefix}{h}" not in all_handles]
        if missing:
            raise RuntimeError(f"Handles {missing} not found in the object SRDF.")

        # Generic handle -> tool conversion. The tool frame z axis points into
        # the hole, so the approach is along the rotated z axis. Rotation around
        # it is left free: the spindle is axisymmetric and the tool joint is
        # locked, so constraining it would leave the 6 joints no redundancy.
        for name in self._handles:
            handle = robot.handles()[f"{prefix}{name}"]
            handle.localPosition = handle.localPosition * self._handle_to_tool
            handle.mask = [True, True, True, True, True, False]
            handle.approachingDirection = np.array([0.0, 0.0, 1.0])

        self._q_idx = [self._joint_idx_q(j) for j in self._moving_joints]
        self._v_idx = [self._joint_idx_v(j) for j in self._moving_joints]
        self._object_idx = self._joint_idx_q(f"{self._object_name}/root_joint", False)

        self.q_init = pin.neutral(self.model).copy()
        for name, value in self._locked_joints.items():
            self._set_joint_value(self.q_init, name, value)
        self._T_object = None

        self._pin_data = self.model.createData()

    def _hpp_name(self, joint_name: str, prefixed: bool = True) -> str:
        return f"{self._robot_name}/{joint_name}" if prefixed else joint_name

    def _joint_idx_q(self, joint_name: str, prefixed: bool = True) -> int:
        jid = self.model.getJointId(self._hpp_name(joint_name, prefixed))
        if jid >= self.model.njoints:
            raise RuntimeError(f"Joint '{joint_name}' not found in the HPP model.")
        return self.model.joints[jid].idx_q

    def _joint_idx_v(self, joint_name: str) -> int:
        jid = self.model.getJointId(self._hpp_name(joint_name))
        return self.model.joints[jid].idx_v

    def _set_joint_value(self, q: np.ndarray, joint_name: str, value: float) -> None:
        jid = self.model.getJointId(self._hpp_name(joint_name))
        if jid >= self.model.njoints:
            raise RuntimeError(f"Joint '{joint_name}' not found in the HPP model.")
        joint = self.model.joints[jid]
        if joint.nq == 2 and joint.nv == 1:
            q[joint.idx_q : joint.idx_q + 2] = [np.cos(value), np.sin(value)]
        else:
            q[joint.idx_q] = value

    # ── Constraint graph (fixed demo `_setup_graph`) ─────────────────────────

    def _setup_graph(self) -> None:
        robot = self.robot
        model = self.model

        problem = Problem(robot)
        graph = Graph("robot", robot, problem)
        factory = ConstraintGraphFactory(graph)
        graph.maxIterations(40)
        graph.errorThreshold(1e-3)
        factory.setGrippers([self._gripper])
        factory.setObjects(
            [self._object_name],
            [[f"{self._object_name}/{h}" for h in self._handles]],
            [[]],
        )
        factory.generate()

        self._transitions = {}
        for h in self._handles:
            prefix = f"{self._gripper} > {self._object_name}/{h} | f"
            self._transitions[h] = (
                graph.getTransition(prefix + "_01"),
                graph.getTransition(prefix + "_12"),
            )
        self._free_transition = graph.getTransition(FREE_LOOP_TRANSITION)

        cts = ComparisonTypes()
        cts[:] = [ComparisonType.EqualToZero]

        def _lock(joint_name: str, value: float) -> LockedJoint:
            j = model.joints[model.getJointId(self._hpp_name(joint_name))]
            if j.nq == 2 and j.nv == 1:
                locked_val = np.array([np.cos(value), np.sin(value)])
            else:
                locked_val = np.array([value])
            return LockedJoint(robot, self._hpp_name(joint_name), locked_val, cts)

        # Lock every robot joint which is not a moving joint (including the
        # tool joint) at its `locked_joints` value, else at 0.
        free = set(self._moving_joints)
        locked = []
        prefix = f"{self._robot_name}/"
        for jid in range(1, model.njoints):
            full_name = model.names[jid]
            if not full_name.startswith(prefix):
                continue
            name = full_name[len(prefix) :]
            if name in free or model.joints[jid].nv == 0:
                continue
            locked.append(_lock(name, self._locked_joints.get(name, 0.0)))
        graph.addNumericalConstraintsToGraph(locked)

        sm = SecurityMargins(
            problem, factory, [self._robot_name, self._object_name], robot
        )
        sm.setSecurityMarginBetween(
            self._robot_name, self._object_name, self._security_margin
        )
        sm.apply()

        object_root = f"{self._object_name}/root_joint"
        # Free motions (tuck) start at a pregrasp, where the gripper/tool are
        # closer to the object than the global margin: use the approach margin.
        for jname in model.names:
            if jname.startswith(prefix) and (
                "gripper_right" in jname or "deburring_tool" in jname
            ):
                graph.setSecurityMarginForTransition(
                    self._free_transition, jname, object_root, self._approach_tool_margin
                )
        for approach, insert in self._transitions.values():
            for jname in model.names:
                if not jname.startswith(prefix):
                    continue
                # Insert: no margin at all (the tool enters the hole)
                graph.setSecurityMarginForTransition(
                    insert, jname, object_root, float("-inf")
                )
                # Approach: gripper/tool get closer than the global margin
                if "gripper_right" in jname or "deburring_tool" in jname:
                    graph.setSecurityMarginForTransition(
                        approach, jname, object_root, self._approach_tool_margin
                    )

        graph.initialize()
        problem.constraintGraph(graph)

        self.problem = problem
        self.graph = graph

    # ── Object pose ──────────────────────────────────────────────────────────

    def update_object_pose(self, T_object: pin.SE3, margin: float = 0.001) -> None:
        """Place the deburred object (fixed demo `_set_pylone_bounds`)."""
        if self._T_object is not None and self._T_object.isApprox(T_object, 1e-6):
            return
        with self._lock:
            xyzquat = pin.SE3ToXYZQUAT(T_object)
            x, y, z = xyzquat[:3]
            inf = float("Inf")
            self.robot.setJointBounds(
                f"{self._object_name}/root_joint",
                [x - margin, x + margin, y - margin, y + margin, z - margin, z + margin]
                + [-inf, inf] * 4,
            )
            self.q_init[self._object_idx : self._object_idx + 7] = xyzquat
            self._T_object = T_object.copy()

    # ── Configuration helpers ────────────────────────────────────────────────

    @property
    def handles(self) -> list[str]:
        return list(self._handles)

    def full_config(self, q_arm: np.ndarray) -> np.ndarray:
        q = self.q_init.copy()
        q[self._q_idx] = q_arm
        return q

    def arm_config(self, q_full: np.ndarray) -> np.ndarray:
        return np.asarray(q_full)[self._q_idx].copy()

    def _check_config(self, q: np.ndarray, label: str) -> None:
        res, report = self._free_transition.pathValidation().validateConfiguration(q)
        if not res:
            raise RuntimeError(f"{label} configuration is in collision: {report}")

    # ── Planning (fixed demo `plan`) ─────────────────────────────────────────

    def _optimize(self, path, label: str):
        shortcut = RandomShortcut(self.problem)
        spline_opt = SplineGradientBased_bezier3(self.problem)
        try:
            for i in range(self._shortcut_passes):
                tr_before = path.timeRange()
                new_path = shortcut.optimize(path)
                tr_after = new_path.timeRange()
                gain = (tr_before.second - tr_before.first) - (
                    tr_after.second - tr_after.first
                )
                path = new_path
                if gain < 1e-3:
                    break
        except Exception as e:
            self._info(f"{label}: shortcut failed: {e}")
        try:
            path = spline_opt.optimize(path)
        except Exception as e:
            self._info(f"{label}: spline optimisation failed: {e}")
        return path

    def _plan(self, transition, q_start: np.ndarray, q_goal: np.ndarray, label: str):
        planner = TransitionPlanner(self.problem)
        planner.maxIterations(self._max_iterations)
        planner.setTransition(transition)
        q_goals = np.zeros((1, self.robot.configSize()), order="F")
        q_goals[0, :] = q_goal
        path = planner.planPath(q_start, q_goals, True)
        if path is None:
            raise RuntimeError(f"Failed to find path for {label}!")
        return self._optimize(path, label)

    def plan_to_handle(self, q_arm: np.ndarray, handle: str):
        """Plan the approach to the pregrasp of `handle`.

        Returns:
            (path, qpg_arm, qg_arm): HPP path from `q_arm` to the pregrasp, and
            arm configurations at pregrasp and grasp.
        """
        if handle not in self._transitions:
            raise RuntimeError(
                f"Handle '{handle}' is not registered in the HPP graph. "
                f"Registered: {self._handles}"
            )
        approach, insert = self._transitions[handle]
        with self._lock:
            q_init = self.full_config(q_arm)
            self._check_config(q_init, "Initial")

            shooter = self.problem.configurationShooter()
            qpg = None
            n_ik_fail = n_col_fail = 0
            for _ in range(self._max_attempts):
                res, q_cand, _ = self.graph.generateTargetConfig(
                    approach, q_init, shooter.shoot()
                )
                if not res:
                    n_ik_fail += 1
                    continue
                res, _ = approach.pathValidation().validateConfiguration(q_cand)
                if not res:
                    n_col_fail += 1
                    continue
                qpg = q_cand
                break
            if qpg is None:
                raise RuntimeError(
                    f"Failed to find collision-free pregrasp for '{handle}' in "
                    f"{self._max_attempts} attempts (IK failures: {n_ik_fail}, "
                    f"collisions: {n_col_fail})."
                )
            res, qg, err = self.graph.generateTargetConfig(insert, qpg, qpg)
            if not res:
                raise RuntimeError(
                    f"Failed to generate grasp configuration for '{handle}' "
                    f"(error {err:.2e})."
                )
            self._info(f"Planning approach to '{handle}'...")
            path = self._plan(approach, q_init, qpg, f"approach to '{handle}'")
        self._show_path(path)
        return path, self.arm_config(qpg), self.arm_config(qg)

    def plan_to_config(self, q_arm: np.ndarray, q_arm_goal: np.ndarray, label: str):
        """Plan a free motion (no grasp) between two arm configurations."""
        with self._lock:
            q_init = self.full_config(q_arm)
            q_goal = self.full_config(q_arm_goal)
            self._check_config(q_init, "Initial")
            self._check_config(q_goal, f"Goal ({label})")
            self._info(f"Planning motion to '{label}'...")
            path = self._plan(self._free_transition, q_init, q_goal, label)
        self._show_path(path)
        return path

    def sample_path(self, path, dt: float, slowdown_factor: float) -> np.ndarray:
        """Sample an HPP path every `dt`, stretched in time by `slowdown_factor`
        (fixed demo `_sample_path`, `trajectory.time_scale`)."""
        tr = path.timeRange()
        t_min, t_max = tr.first, tr.second
        n = max(2, int(np.ceil((t_max - t_min) * slowdown_factor / dt)) + 1)
        times = np.linspace(t_min, t_max, n)
        return np.array([self.arm_config(path.eval(t)[0]) for t in times])

    # ── Viser (fixed demo `init_viewer` / `play`) ────────────────────────────

    def init_viewer(self, open_browser: bool = False) -> None:
        from pyhpp_viser import Viewer

        self._viewer = Viewer(self.robot)
        self._viewer.initViewer(open=open_browser, loadModel=True)
        self._viewer.setProblem(self.problem)
        self._viewer.setGraph(self.graph)
        self._viewer(self.q_init)
        self._viewer_thread = threading.Thread(target=self._viewer_loop, daemon=True)
        self._viewer_thread.start()
        self._info("Viser viewer ready. The last planned path is played in a loop.")

    def _show_path(self, path) -> None:
        if self._viewer is None:
            return
        try:
            self._viewer.loadPath(path)
        except Exception:
            pass
        self._viewer_path = path

    def _viewer_loop(self, n: int = 100, dt: float = 0.05) -> None:
        while True:
            path = self._viewer_path
            if path is None:
                time.sleep(0.5)
                continue
            t0, tf = path.timeRange().first, path.timeRange().second
            for i in range(n):
                if self._viewer_path is not path:
                    break
                self._viewer(path.eval(t0 + i * (tf - t0) / (n - 1))[0])
                time.sleep(dt)
            time.sleep(1.0)
