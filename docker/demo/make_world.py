"""Derive a Gazebo world from the authors' empty.sdf.

usage: make_world.py OUT.sdf REAL_TIME_FACTOR [workpiece]

Only two things change: the real-time factor (the controllers follow simulated
time, so a slower world gives them more CPU time per step) and, on request, the
workpiece of demo 07 as a fixed body. The authors' launch file publishes the
workpiece for the planner and the MPC only; without a body in Gazebo the tool
would push against nothing. With JOINT_ARMATURE set (see joint_model.sh) the
plugin for the motor inertia is added too.
"""

import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share

# Pose given to dummy_pylone_detection_publisher in the launch file of demo 07
PYLONE = (0.45, -0.116, 0.739)
# base_box_link relative to pylone_link, from urdf/environment.urdf.xacro
BOX = "0.01 0.015 -0.50 0 0 -0.02"

WORKPIECE = """
    <model name="workpiece">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="pylone_link">
        <collision name="pylone">
          <geometry><mesh><uri>file://{mesh}</uri></mesh></geometry>
        </collision>
        <visual name="pylone">
          <geometry><mesh><uri>file://{mesh}</uri></mesh></geometry>
        </visual>
        <collision name="base_box">
          <pose>{box}</pose>
          <geometry><box><size>0.45 0.6 0.435</size></box></geometry>
        </collision>
      </link>
    </model>
"""

ARMATURE = """
    <plugin filename="{library}" name="osrr::JointArmature">
      <compensated_damping>{damping}</compensated_damping>
      {joints}
    </plugin>
"""


def main():
    out, factor = Path(sys.argv[1]), float(sys.argv[2])
    text = Path(share("franka_description"), "worlds", "empty.sdf").read_text()
    old = "<real_time_factor>1.0</real_time_factor>"
    if old not in text:
        raise SystemExit("empty.sdf has no real_time_factor of 1.0")
    text = text.replace(old, f"<real_time_factor>{factor}</real_time_factor>")
    if "workpiece" in sys.argv[3:]:
        # The collision mesh of the package is simplified and has no holes; the
        # visual mesh has them (10 mm radius, 5 mm plate).
        mesh = Path(share("agimus_demo_07_deburring"), "urdf/meshes/visual/pylone.stl")
        x, y, z = PYLONE
        body = WORKPIECE.format(x=x, y=y, z=z, mesh=mesh, box=BOX)
        text = text.replace("  </world>", body + "  </world>")
    armature = float(os.environ.get("JOINT_ARMATURE") or 0)
    if armature:
        plugin = ARMATURE.format(
            library=os.environ.get(
                "ARMATURE_LIBRARY", "/opt/osrr/libjoint_armature.so"
            ),
            damping=armature / 0.001,  # max_step_size
            joints="".join(f"<joint>fer_joint{i}</joint>" for i in range(1, 8)),
        )
        text = text.replace("  </world>", plugin + "  </world>")
    out.write_text(text)


if __name__ == "__main__":
    main()
