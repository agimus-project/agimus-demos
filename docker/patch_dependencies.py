"""Repair three incompatibilities between the packages of the authors' image.

usage: patch_dependencies.py INSTALL_FOLDER

1. agimus_pytroller (main, since 19f1a00) imports Callable from `abc`; it lives
   in `collections.abc`. Without this no controller of demo 07 can be loaded.
2. agimus_controller at the commit pinned in agimus_dev.repos (c62ed3b) asserts
   that a reference has exactly one end-effector pose, also in the *Static
   residuals made for several frames. Demo 07 sends two frames (tool pose and
   force sensor), so its first reference aborts Gazebo. Upstream removed these
   assertions on 2026-08-20 (f1e55ab); so does this.
3. The same version copies the bounds of the collision constraints from
   Crocoddyl's constraint manager before the first calc fills them, that is
   from uninitialised memory. Upstream sets them once at build time since
   2026-12-01 (11a5db4); the same code is inserted here.
"""

import re
import sys
from pathlib import Path


BOUNDS = '''
def _set_constraint_bounds(iam, constraints) -> None:
    """Bounds of the active constraints, in the manager's order (by name)."""
    if constraints is None or constraints.ng == 0:
        return
    items = sorted(constraints.constraints.todict().items())
    active = [item.constraint for _, item in items if item.active]
    g_lb, g_ub = iam.g_lb.copy(), iam.g_ub.copy()
    g_lb[: constraints.ng] = np.concatenate([c.lb for c in active])
    g_ub[: constraints.ng] = np.concatenate([c.ub for c in active])
    iam.g_lb, iam.g_ub = g_lb, g_ub


@dataclasses.dataclass
class IAMSoftContactAugmented(IntegratedActionModelAbstract):
'''


def patch(root, name, pattern, new, count):
    files = [p for p in root.rglob(name) if p.is_file()]
    if len(files) != 1:
        raise SystemExit(f"{name}: expected one file, found {files}")
    text, done = re.subn(pattern, new, files[0].read_text(), flags=re.M | re.S)
    if done != count:
        raise SystemExit(f"{files[0]}: {done} replacements, expected {count}")
    files[0].write_text(text)
    print(f"{files[0]}: {done} replacements")


def main():
    root = Path(sys.argv[1])
    patch(
        root,
        "agimus_pytroller_base.py",
        r"^from abc import ABC, Callable, abstractmethod$",
        "from abc import ABC, abstractmethod\nfrom collections.abc import Callable",
        1,
    )
    patch(
        root,
        "ocp_croco_generic.py",
        r"^        assert len\(pt\.point\.end_effector_poses\) == 1, \(\n[^\n]*\n"
        r"        \)\n(?=        assert self\.frame_id in )",
        "",
        3,
    )
    name = "ocp_croco_generic_force_feedback.py"
    patch(
        root,
        name,
        r"^@dataclasses\.dataclass\n"
        r"class IAMSoftContactAugmented\(IntegratedActionModelAbstract\):\n",
        BOUNDS.lstrip("\n"),
        1,
    )
    patch(
        root,
        name,
        r"^        if len\(obj\.differential\.constraints\.constraints\) > 0:\n"
        r"[^\n]*\n[^\n]*\n",
        "",
        1,
    )
    patch(
        root,
        name,
        r"(self\.step_time, self\.with_cost_residual\n        \)\n)",
        r"\1        _set_constraint_bounds(iam, differential.constraints)\n",
        1,
    )


if __name__ == "__main__":
    main()
