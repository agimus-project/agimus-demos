import os
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
import xacro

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

# Collision geometry of the deburring tool, extending along -z of
# gripper_right_tool_holder.
DEBURRING_TOOL_URDF = (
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

# Security margin between the robot base and the right arm links [m]. The
# robot is anchored, so its base (base_link, wheels, suspensions, lasers,
# torso base / fixed column) is attached to the `universe` joint. HPP margins
# are per joint pair, so the ground, also on `universe`, gets it as well.
# arm_right_1/2 are left out: they sit next to the torso column.
BASE_ARM_SECURITY_MARGIN = 0.02
BASE_JOINT = "universe"
BASE_MARGIN_ARM_JOINTS = [f"arm_right_{i}_joint" for i in range(3, 8)]

# Measured joints can sit slightly past a limit (joint resting on its stop,
# encoder noise), HPP rejects such configurations as out of range.
JOINT_LIMIT_TOLERANCE = 1e-3  # [rad]


def joint_configuration(joint, value: float) -> np.ndarray:
    """Configuration of a one dof joint, continuous joints use (cos, sin)."""
    if joint.nq == 2 and joint.nv == 1:
        return np.array([np.cos(value), np.sin(value)])
    return np.array([value])


def path_duration(path) -> float:
    time_range = path.timeRange()
    return time_range.second - time_range.first


def load_model_from_string(
    robot: Device, name: str, root_joint_type: str, urdf_str: str, srdf_path: str
) -> None:
    """`urdf.loadModel` taking the URDF content instead of a path."""
    with tempfile.NamedTemporaryFile(suffix=".urdf", delete=False, mode="w") as tmp:
        tmp.write(urdf_str)
    try:
        urdf.loadModel(
            robot,
            0,
            name,
            root_joint_type,
            f"file://{tmp.name}",
            srdf_path,
            pin.SE3.Identity(),
        )
    finally:
        os.unlink(tmp.name)


# Suffixes of the capsule links: arm links use `_link_sc`, the ATC capsule of
# pal_atc_description is `<name>_pal_atc_sc_link`.
SC_CAPSULE_SUFFIXES = ("_link_sc", "_sc_link")


def strip_sc_capsules(urdf_str: str) -> str:
    """Remove the simplified capsules (`SC_CAPSULE_SUFFIXES`) from the URDF.

    They are oversized on purpose for the collision avoidance of the MPC, HPP
    checks collisions against the real link geometry.
    """
    root = ET.fromstring(urdf_str)
    for link in list(root.findall("link")):
        if link.get("name", "").endswith(SC_CAPSULE_SUFFIXES):
            root.remove(link)
    for joint in list(root.findall("joint")):
        child = joint.find("child")
        if child is not None and child.get("link", "").endswith(SC_CAPSULE_SUFFIXES):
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
        self._viewer_path = None
        self._collision_viewer = None

        self._setup_model(
            robot_description,
            robot_srdf_path,
            object_urdf_path,
            object_srdf_path,
            ground_urdf_path,
            ground_srdf_path,
        )
        self._setup_graph()

    def _info(self, msg: str) -> None:
        if self._log is not None:
            self._log.info(msg)
        else:
            print(msg, flush=True)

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
        urdf_str = urdf_str.replace("</robot>", DEBURRING_TOOL_URDF + "\n</robot>")

        robot = Device(self._robot_name)
        load_model_from_string(
            robot, self._robot_name, "anchor", urdf_str, robot_srdf_path
        )
        urdf.loadModel(
            robot,
            0,
            "ground",
            "anchor",
            ground_urdf_path,
            ground_srdf_path,
            pin.SE3.Identity(),
        )
        if object_urdf_path.endswith(".xacro"):
            load_model_from_string(
                robot,
                self._object_name,
                "freeflyer",
                xacro.process_file(object_urdf_path).toxml(),
                object_srdf_path,
            )
        else:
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

        # HandleMap has no keys(), its entries have key() / data() methods.
        all_handles = [entry.key() for entry in robot.handles()]
        prefix = f"{self._object_name}/"
        if self._handles == ["*"]:
            self._handles = sorted(
                h[len(prefix) :] for h in all_handles if h.startswith(prefix)
            )
        missing = [h for h in self._handles if f"{prefix}{h}" not in all_handles]
        if missing:
            raise RuntimeError(f"Handles {missing} not found in the object SRDF.")

        # The tool frame z axis points into the hole. The full 6D pose is
        # constrained, as in the fixed demo: the tool z axis is the axis of
        # arm_right_7_joint, so a free rotation around it would leave the tool
        # joint undetermined. The 7 arm joints keep one degree of redundancy.
        for name in self._handles:
            handle = robot.handles()[f"{prefix}{name}"]
            handle.localPosition = handle.localPosition * self._handle_to_tool
            handle.mask = [True, True, True, True, True, True]
            handle.approachingDirection = np.array([0.0, 0.0, 1.0])

        self._q_idx = [self._joint_idx_q(j) for j in self._moving_joints]
        self._object_idx = self._joint_idx_q(f"{self._object_name}/root_joint", False)

        self.q_init = pin.neutral(self.model).copy()
        for name, value in self._locked_joints.items():
            self._set_joint_value(self.q_init, name, value)
        self._T_object = None

    def _hpp_name(self, joint_name: str, prefixed: bool = True) -> str:
        return f"{self._robot_name}/{joint_name}" if prefixed else joint_name

    def _joint_idx_q(self, joint_name: str, prefixed: bool = True) -> int:
        jid = self.model.getJointId(self._hpp_name(joint_name, prefixed))
        if jid >= self.model.njoints:
            raise RuntimeError(f"Joint '{joint_name}' not found in the HPP model.")
        return self.model.joints[jid].idx_q

    def _set_joint_value(self, q: np.ndarray, joint_name: str, value: float) -> None:
        jid = self.model.getJointId(self._hpp_name(joint_name))
        if jid >= self.model.njoints:
            raise RuntimeError(f"Joint '{joint_name}' not found in the HPP model.")
        joint_q = joint_configuration(self.model.joints[jid], value)
        idx_q = self.model.joints[jid].idx_q
        q[idx_q : idx_q + len(joint_q)] = joint_q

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
            hpp_name = self._hpp_name(joint_name)
            joint = model.joints[model.getJointId(hpp_name)]
            return LockedJoint(robot, hpp_name, joint_configuration(joint, value), cts)

        # Every robot joint which is not moving (torso, left arm, spindle...) is
        # locked at its `locked_joints` value, else at 0.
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

        # Keep the arm further from the robot base on every planned transition.
        planned_transitions = [self._free_transition] + [
            t for pair in self._transitions.values() for t in pair
        ]
        for name in BASE_MARGIN_ARM_JOINTS:
            hpp_name = self._hpp_name(name)
            if model.getJointId(hpp_name) >= model.njoints:
                raise RuntimeError(f"Joint '{name}' not found in the HPP model.")
            for transition in planned_transitions:
                graph.setSecurityMarginForTransition(
                    transition, hpp_name, BASE_JOINT, BASE_ARM_SECURITY_MARGIN
                )

        object_root = f"{self._object_name}/root_joint"
        robot_joints = [name for name in model.names if name.startswith(prefix)]
        tool_joints = [
            name
            for name in robot_joints
            if "gripper_right" in name or "deburring_tool" in name
        ]
        # The tool goes closer to the object than the global margin on the
        # approach and on free motions (tuck starts at a pregrasp), and enters
        # the hole on insertion.
        for name in tool_joints:
            graph.setSecurityMarginForTransition(
                self._free_transition, name, object_root, self._approach_tool_margin
            )
        for approach, insert in self._transitions.values():
            for name in robot_joints:
                graph.setSecurityMarginForTransition(
                    insert, name, object_root, float("-inf")
                )
            for name in tool_joints:
                graph.setSecurityMarginForTransition(
                    approach, name, object_root, self._approach_tool_margin
                )

        graph.initialize()
        problem.constraintGraph(graph)

        self.problem = problem
        self.graph = graph

    def update_object_pose(self, T_object: pin.SE3, margin: float = 0.001) -> None:
        """Place the deburred object by bounding its free-flyer joint."""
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

    @property
    def handles(self) -> list[str]:
        return list(self._handles)

    def full_config(self, q_arm: np.ndarray) -> np.ndarray:
        q_arm = np.asarray(q_arm, dtype=float)
        lo = self.model.lowerPositionLimit[self._q_idx]
        hi = self.model.upperPositionLimit[self._q_idx]
        outside = (q_arm < lo - JOINT_LIMIT_TOLERANCE) | (
            q_arm > hi + JOINT_LIMIT_TOLERANCE
        )
        if np.any(outside):
            names = [self._moving_joints[i] for i in np.flatnonzero(outside)]
            raise RuntimeError(
                f"Configuration out of joint limits by more than "
                f"{JOINT_LIMIT_TOLERANCE} rad on {names}: {q_arm[outside]}."
            )
        q = self.q_init.copy()
        q[self._q_idx] = np.clip(q_arm, lo, hi)
        return q

    def arm_config(self, q_full: np.ndarray) -> np.ndarray:
        return np.asarray(q_full)[self._q_idx].copy()

    def _check_config(self, q: np.ndarray, label: str) -> None:
        res, report = self._free_transition.pathValidation().validateConfiguration(q)
        if not res:
            raise RuntimeError(f"{label} configuration is in collision: {report}")

    def _optimize(self, path, label: str):
        shortcut = RandomShortcut(self.problem)
        spline_opt = SplineGradientBased_bezier3(self.problem)
        try:
            for _ in range(self._shortcut_passes):
                new_path = shortcut.optimize(path)
                gain = path_duration(path) - path_duration(new_path)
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

            # Same as the fixed demo: the first pregrasp which projects and is
            # collision free is kept, its grasp is computed afterwards and a
            # failure of the grasp is not retried with another pregrasp.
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
                    f"Failed to find a collision-free pregrasp for '{handle}' in "
                    f"{self._max_attempts} attempts (IK failures: {n_ik_fail}, "
                    f"collisions: {n_col_fail})."
                )
            res, qg, _ = self.graph.generateTargetConfig(insert, qpg, qpg)
            if not res:
                raise RuntimeError(f"Failed to generate the grasp of '{handle}'.")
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

    def sample_path(
        self,
        path,
        dt: float,
        slowdown_factor: float,
        max_joint_velocity: np.ndarray | None = None,
    ) -> np.ndarray:
        """Sample an HPP path every `dt`.

        The path parameter follows a quintic (minimum jerk) time law, so the
        motion starts and stops at zero velocity and acceleration. Its duration
        is the HPP duration stretched by `slowdown_factor`, lengthened if
        needed so that no joint exceeds `max_joint_velocity`: HPP's own timing
        gives no such bound.
        """
        tr = path.timeRange()
        t_min, t_max = tr.first, tr.second
        length = t_max - t_min
        duration = length * slowdown_factor
        if max_joint_velocity is not None and length > 0:
            # Peak |dq/ds| along the path (s in HPP time), finely sampled.
            s = np.linspace(t_min, t_max, max(50, int(np.ceil(length / 1e-3))))
            q = np.array([self.arm_config(path.eval(t)[0]) for t in s])
            dq_ds = np.abs(np.diff(q, axis=0)) / np.diff(s)[:, None]
            # Quintic law: peak ds/dt = 1.875 * length / duration.
            needed = 1.875 * length * np.max(dq_ds / np.asarray(max_joint_velocity))
            duration = max(duration, needed)
        n = max(2, int(np.ceil(duration / dt)) + 1)
        tau = np.linspace(0.0, 1.0, n)
        law = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        times = t_min + law * length
        return np.array([self.arm_config(path.eval(t)[0]) for t in times])

    def init_viewer(self, open_browser: bool = False, port: int = 8080) -> None:
        try:
            from pyhpp_viser import Viewer
        except ImportError:
            self._init_collision_viewer(port)
            return

        self._viewer = Viewer(self.robot)
        self._viewer.initViewer(open=open_browser, loadModel=True)
        self._viewer.setProblem(self.problem)
        self._viewer.setGraph(self.graph)
        self._viewer(self.q_init)
        threading.Thread(target=self._viewer_loop, daemon=True).start()
        self._info("Viser viewer ready. The last planned path is played in a loop.")

    def _init_collision_viewer(self, port: int) -> None:
        """Viser window of the HPP model, its collision pairs and the last path.

        Used when pyhpp_viser is not installed.
        """
        from agimus_controller.viewer.collision_viser import CollisionViser

        geom_model = self.robot.geomModel()
        names = [g.name for g in geom_model.geometryObjects]
        pairs = [
            (names[cp.first], names[cp.second]) for cp in geom_model.collisionPairs
        ]
        description = (
            "Model of the HPP planner (robot without the `*_link_sc` capsules, with "
            "the deburring tool, ground and object). Pairs: collision pairs of the "
            "HPP geometry model.\n\n"
            f"Security margins: robot / object {self._security_margin * 1e3:.0f} mm, "
            f"tool on approach and free motions {self._approach_tool_margin * 1e3:.0f} mm, "
            "none on insertion. Robot base / arm_right_3..7 "
            f"{BASE_ARM_SECURITY_MARGIN * 1e3:.0f} mm."
        )
        self._collision_viewer = CollisionViser(
            title="HPP collision model",
            model=self.model,
            collision_model=geom_model,
            pairs=pairs,
            visual_model=self.robot.visualModel(),
            pair_info={p: "HPP pair" for p in pairs},
            description=description,
            warning_distance=self._security_margin,
            port=port,
            logger=self._log,
        )
        # No live configuration: the arm joints of q_init are at neutral, the
        # window only shows planned paths.
        self._info(
            "HPP Viser window ready (pyhpp_viser not installed, collision viewer)."
        )

    def _show_path(self, path) -> None:
        if self._collision_viewer is not None:
            try:
                tr = path.timeRange()
                times = np.linspace(tr.first, tr.second, 60)
                configs = np.array([path.eval(t)[0] for t in times])
                self._collision_viewer.set_trajectories(
                    {"HPP path": configs},
                    f"Last HPP path, {len(configs)} samples over "
                    f"{tr.second - tr.first:.2f} (HPP time).",
                )
            except Exception as e:
                self._info(f"Cannot show the HPP path: {e}")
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
