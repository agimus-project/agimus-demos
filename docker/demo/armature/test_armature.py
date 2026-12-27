"""Double pendulum with armature and friction: Gazebo with the plugin against Pinocchio.

usage: test_armature.py [PLUGIN.so]
"""

import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import pinocchio as pin

DT, STEPS = 1e-3, 1000
MASS, COM, INERTIA = 1.5, [0.02, 0.05, -0.2], [0.01, 0.012, 0.004]

LINK = """<link name="{name}"><pose relative_to="{frame}">0 0 0 0.3 0 0</pose>
<inertial><pose>0.02 0.05 -0.2 0 0 0</pose><mass>1.5</mass><inertia>
<ixx>0.01</ixx><iyy>0.012</iyy><izz>0.004</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
</inertia></inertial></link>"""
JOINT = """<joint name="{name}" type="revolute"><parent>{parent}</parent>
<child>{child}</child><axis><xyz>{axis}</xyz><dynamics><damping>{damping}</damping>
<friction>{friction}</friction></dynamics></axis></joint>"""
WORLD = """<sdf version="1.9"><world name="w"><physics name="p" type="ignored">
<max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor></physics>
<plugin filename="ignition-gazebo-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="{plugin}" name="osrr::JointArmature">
<compensated_damping>{damping}</compensated_damping><joint>j1</joint><joint>j2</joint>
<log>{log}</log></plugin>
<model name="m"><link name="b"/>
<joint name="fix" type="fixed"><parent>world</parent><child>b</child></joint>
<frame name="f1" attached_to="b"/>
<frame name="f2" attached_to="l1"><pose>0 0 -0.4 0 0 0.4</pose></frame>
{bodies}</model></world></sdf>"""


def gazebo(plugin, armature, friction):
    damping = armature / DT
    values = {"damping": damping, "friction": friction}
    bodies = (
        LINK.format(name="l1", frame="f1")
        + JOINT.format(name="j1", parent="b", child="l1", axis="1 0 0", **values)
        + LINK.format(name="l2", frame="f2")
        + JOINT.format(name="j2", parent="l1", child="l2", axis="0 1 0", **values)
    )
    with tempfile.TemporaryDirectory() as folder:
        world, log = Path(folder, "world.sdf"), Path(folder, "log.txt")
        world.write_text(
            WORLD.format(plugin=plugin, damping=damping, log=log, bodies=bodies)
        )
        command = ["ign", "gazebo", "-s", "-r", "--iterations", str(STEPS), str(world)]
        subprocess.run(command, check=True, capture_output=True)
        rows = [line.split() for line in log.read_text().splitlines()]
    data = np.array([row for row in rows if len(row) == 5], float)
    return data[:, [1, 3, 2, 4]]


def reference(armature, friction):
    inertia = pin.Inertia(MASS, np.array(COM), np.diag(INERTIA))
    tilt = pin.SE3(pin.rpy.rpyToMatrix(0.3, 0, 0), np.zeros(3))
    second = pin.SE3(pin.rpy.rpyToMatrix(0, 0, 0.4), np.array([0, 0, -0.4])) * tilt
    model = pin.Model()
    a = model.addJoint(0, pin.JointModelRX(), tilt, "j1")
    b = model.addJoint(a, pin.JointModelRY(), second, "j2")
    for joint in (a, b):
        model.appendBodyToJoint(joint, inertia, pin.SE3.Identity())
    model.armature = np.full(2, armature)
    data, q, v, rows = model.createData(), np.zeros(2), np.zeros(2), []
    for _ in range(STEPS):
        free = v + DT * pin.aba(model, data, q, v, np.zeros(2))
        mass = np.triu(pin.crba(model, data, q))
        inverse = np.linalg.inv(mass + np.triu(mass, 1).T)
        impulse = np.zeros(2)
        for _ in range(60):  # friction impulses, projected Gauss-Seidel
            for i in range(2):
                speed = (free + inverse @ impulse)[i]
                impulse[i] = np.clip(
                    impulse[i] - speed / inverse[i, i], -friction * DT, friction * DT
                )
        v = free + inverse @ impulse
        q = q + DT * v
        rows.append(np.r_[q, v])
    return np.array(rows)


def main():
    plugin = sys.argv[1] if len(sys.argv) > 1 else "/opt/osrr/libjoint_armature.so"
    good = True
    for armature in (0.0, 0.1):
        for friction in (0.0, 0.2, 1.0):
            ours, exact = (
                gazebo(plugin, armature, friction),
                reference(armature, friction),
            )
            error = np.abs(ours[-900:] - exact[-900:]).max(0)
            good &= error[:2].max() < 2e-3
            print(
                f"armature {armature}, friction {friction}: largest difference"
                f" {error[:2].max():.1e} rad, {error[2:].max():.1e} rad/s"
                f" (motion {np.abs(exact[:, :2]).max():.2f} rad)"
            )
    print("armature test:", "PASS" if good else "FAIL")
    sys.exit(not good)


if __name__ == "__main__":
    main()
