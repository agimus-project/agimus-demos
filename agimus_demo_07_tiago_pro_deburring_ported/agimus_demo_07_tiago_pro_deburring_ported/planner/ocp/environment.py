"""Environment description of the OCP smoother, generated with xacro.

The OCP smoother needs the simplified collision links of the environment
(`with_sc:=true`: TIAGo base box, torso capsule, pylone capsules). Instead of
relying on whatever is published on `/environment_description`, the planner
generates it itself from the `environment.urdf.xacro` of this package, with
the same arguments as `generate_description_publishers()` in
`launch/bringup.launch.py`.
"""

import os
import shutil
import subprocess

import pinocchio as pin
from ament_index_python.packages import get_package_share_directory

PKG = "agimus_demo_07_tiago_pro_deburring_ported"


def environment_xacro_path() -> str:
    return os.path.join(get_package_share_directory(PKG), "urdf", "environment.urdf.xacro")


def generate_ocp_environment_description(T_pylone: pin.SE3) -> str:
    """Runs xacro on `environment.urdf.xacro` with the simplified collision
    links and the pylone at `T_pylone` (in the robot `base_footprint` frame).

    Raises:
        RuntimeError: xacro is not found or fails.
    """
    xacro = shutil.which("xacro")
    if xacro is None:
        raise RuntimeError("'xacro' executable not found in PATH.")
    x, y, z = T_pylone.translation
    roll, pitch, yaw = pin.rpy.matrixToRpy(T_pylone.rotation)
    cmd = [
        xacro,
        environment_xacro_path(),
        "with_sc:=true",
        # 5 x 5 x 1 m box with its top at the ground level, smoother only.
        "with_ground_box:=true",
        f"pylone_x:={x}",
        f"pylone_y:={y}",
        f"pylone_z:={z}",
        f"pylone_roll:={roll}",
        f"pylone_pitch:={pitch}",
        f"pylone_yaw:={yaw}",
    ]
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(
            f"xacro failed ({' '.join(cmd)}):\n{result.stderr.strip()}"
        )
    return result.stdout
