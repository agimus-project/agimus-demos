"""Copy franka_description to PREFIX with other joint friction and damping.

usage: joint_model.py PREFIX   (values from the environment, see joint_model.sh)

An armature a needs a damping of a / 1 ms on top of the wanted one, which the
world plugin in armature/ compensates; see the comment there.
"""

import os
import shutil
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory as share

STEP = 0.001  # max_step_size of the world


def main():
    prefix = Path(sys.argv[1])
    source, target = (
        Path(share("franka_description")),
        prefix / "share/franka_description",
    )
    if prefix.exists():
        shutil.rmtree(prefix)
    shutil.copytree(source, target, ignore=shutil.ignore_patterns("meshes"))
    (target / "meshes").symlink_to(source / "meshes")
    index = prefix / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / "franka_description").touch()

    friction = [float(x) for x in os.environ.get("JOINT_FRICTION", "").split()]
    damping = os.environ.get("JOINT_DAMPING")
    armature = float(os.environ.get("JOINT_ARMATURE") or 0)
    path = target / "robots/fer/dynamics.yaml"
    joints = yaml.safe_load(path.read_text())
    if friction and len(friction) != len(joints):
        raise SystemExit(f"JOINT_FRICTION needs {len(joints)} values")
    for i, name in enumerate(sorted(joints)):
        values = joints[name]["dynamic"] if "dynamic" in joints[name] else joints[name]
        if friction:
            values["friction"] = friction[i]
        if damping:
            values["damping"] = float(damping)
        print(
            f"[joint_model] {name}: friction {values['friction']},"
            f" damping {values['damping']}, armature {armature}"
        )
        values["damping"] += armature / STEP
    path.write_text(yaml.safe_dump(joints, sort_keys=False))


if __name__ == "__main__":
    main()
