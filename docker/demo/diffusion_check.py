"""Sample the released diffusion prior of demo 07 for the authors' seven holes.

usage: diffusion_check.py RECORDING.npz   (any recording of demo 07: robot and
workpiece descriptions are taken from it)

Uses the package's DiffusionPathGenerator and OCPSmoother with the parameters of
config/plastic. The first path starts at the initial configuration of the
controller, every other one where the previous path ended.
"""

import sys
import time

import numpy as np
import pinocchio as pin
import torch
import yaml
from ament_index_python.packages import get_package_share_directory as share
from lightning_fabric.utilities.device_dtype_mixin import _DeviceDtypeModuleMixin

from evaluate import HOLES, JOINTS, TOOL, Run, handles

PENETRATION = 0.0


def stay(self, *_, **__):
    """Replacement for .cuda(), which the generator calls unconditionally."""
    return self


class Watch:
    """Keep the cost of every sample that the smoother returns."""

    def __init__(self, smoother):
        self.smoother, self.costs = smoother, []

    def __call__(self, trajectory, goal):
        path, speed, cost = self.smoother(trajectory, goal)
        self.costs.append(np.inf if cost is None else float(cost))
        return path, speed, cost

    def update_poses(self, pose):
        self.smoother.update_poses(pose)


def build(run, workpiece):
    from agimus_demo_07_deburring.planner.trajecory_smoothers.basic_interpolation import (
        BasicInterpolationSmoother,
    )
    from agimus_demo_07_deburring.planner.trajecory_smoothers.ocp_smoother import (
        OCPSmoother,
    )
    from agimus_demo_07_deburring.planner.trajectory_generators.diffusion_trajectory import (
        DiffusionPathGenerator,
    )

    folder = share("agimus_demo_07_deburring")
    with open(f"{folder}/config/plastic/deburring_path_planner_params.yaml") as f:
        text = f.read()
    config = next(iter(yaml.safe_load(text).values()))["ros__parameters"]
    generators = config["generators_params"]
    model = run.models().robot_model
    basic = BasicInterpolationSmoother(
        model, config["ocp_dt"], np.array(config["max_joint_velocity"])
    )
    smoother = Watch(
        OCPSmoother(
            robot_model=model,
            robot_description=str(run.data["robot_description_with_collision"]),
            environment_description=str(
                run.data["environment_description_with_collision"]
            ),
            interpolation_smoother=basic,
            ee_tool_frame=TOOL,
            moving_joints=JOINTS,
            **{**generators["ocp_smoother"], "callbacks": False},
        )
    )
    correction = pin.SE3(
        pin.rpy.rpyToMatrix(np.array(config["hpp_handle_to_ee_rot"])),
        np.array(config["tool_offset_correction"]),
    )
    generator = DiffusionPathGenerator(
        wights_path=f"{folder}/weights/weights.ckpt",
        robot_model=model,
        ocp_dt=config["ocp_dt"],
        sequence_length=generators["diffusion_generator"]["sequence_length"],
        n_samples=generators["diffusion_generator"]["n_samples"],
        tool_frame_id=TOOL,
        hpp_handle_correction=correction,
        trajectory_smoother=smoother,
    )
    generator.update_deburred_object_pose(workpiece)
    return generator, smoother, correction


class Clearance:
    """Smallest distance between the robot and the workpiece with its base box.

    safety=False: the bodies the robot really has (and has in Gazebo).
    safety=True: the capsules that xacro adds with with_sc:=true for the planner
    and the OCP; the one of the tool reaches 42 mm beyond the centre of its ball.
    """

    SAFETY = [f"{TOOL}_{i}" for i in (1, 2, 3)]
    SAFETY += [f"fer_ref_camera_link_{i}" for i in (0, 1, 2)]

    def __init__(self, run, workpiece, safety=False):
        from agimus_controller.factory.robot_model import (
            RobotModelParameters,
            RobotModels,
        )

        models = RobotModels(
            RobotModelParameters(
                robot_urdf=str(run.data["robot_description_with_collision"]),
                env_urdf=str(run.data["environment_description_with_collision"]),
                moving_joint_names=JOINTS,
                free_flyer=False,
                collision_as_capsule=False,
                self_collision=False,
                armature=np.full(7, 0.1),
            )
        )
        self.model, self.geometry = models.robot_model, models.collision_model.copy()
        self.geometry.removeAllCollisionPairs()
        objects = self.geometry.geometryObjects
        fixed = [
            i
            for i, g in enumerate(objects)
            if g.name.startswith(("pylone_link", "base_box"))
        ]
        arm = [
            i
            for i, g in enumerate(objects)
            if g.name.startswith(("fer_", "camera_link"))
            and "_sc_" not in g.name
            and g.parentJoint > 0
            and (g.name in self.SAFETY) == safety
        ]
        for i in fixed:
            objects[i].placement = workpiece * objects[i].placement
        for a in arm:
            for b in fixed:
                self.geometry.addCollisionPair(pin.CollisionPair(a, b))
        print("  robot:", [objects[i].name for i in arm])
        print("  fixed:", [objects[i].name for i in fixed])
        self.data = self.model.createData()
        self.gdata = self.geometry.createData()

    def __call__(self, path):
        """Smallest distance, the pair and the place on the path (0 to 1)."""
        low = (np.inf, "", 0.0)
        for step, q in enumerate(path):
            pin.computeDistances(self.model, self.data, self.geometry, self.gdata, q)
            distances = [r.min_distance for r in self.gdata.distanceResults]
            k = int(np.argmin(distances))
            if distances[k] < low[0]:
                pair = self.geometry.collisionPairs[k]
                names = [
                    self.geometry.geometryObjects[i].name
                    for i in (pair.first, pair.second)
                ]
                low = (distances[k], " / ".join(names), step / (len(path) - 1))
        return low


def main():
    torch.Tensor.cuda = torch.nn.Module.cuda = stay
    _DeviceDtypeModuleMixin.cuda = stay
    torch.manual_seed(0)
    run = Run(sys.argv[1])
    workpiece = pin.SE3(np.eye(3), np.array([0.45, -0.116, 0.739]))
    generator, smoother, correction = build(run, workpiece)
    clearance = Clearance(run, workpiece)
    margin = Clearance(run, workpiece, safety=True)
    model, known, passed = clearance.model, handles(), 0
    q0 = np.array([1.3, -0.78, 0.0, -2.35, 0.0, 1.57, 0.78])
    for name in HOLES:
        handle, distance = known[name]
        pregrasp = handle * pin.SE3(np.eye(3), np.array([-distance, 0.0, 0.0]))
        smoother.costs.clear()
        begin = time.time()
        points = generator.get_path(q0, pregrasp, name)
        took = time.time() - begin
        path = np.array([p.robot_configuration for p in points])
        data = model.createData()
        pin.framesForwardKinematics(model, data, path[-1])
        end = data.oMf[model.getFrameId(TOOL)]
        gap = (pregrasp * correction).inverse() * end
        # Rotation about the tool axis is free (mask in pylone.srdf)
        axis = np.degrees(np.arccos(np.clip(gap.rotation[2, 2], -1, 1)))
        coarse = path[:: max(1, len(path) // 200)]
        low, pair, where = clearance(coarse)
        good = sum(c < 0.5 for c in smoother.costs)
        full = np.degrees(np.linalg.norm(pin.log3(gap.rotation)))
        error = np.linalg.norm(gap.translation)
        ok = good >= 1 and error <= 0.01 and full <= 5 and low > PENETRATION
        passed += ok
        print(
            f"  {name:20s} samples tried {len(smoother.costs):2d}, accepted {good}"
            f" (best cost {min(smoother.costs):.3g}) | end error {error * 1e3:.1f} mm,"
            f" {full:.1f} deg (axis {axis:.1f}) | clearance {low * 1e3:+.1f} mm"
            f" ({pair}, at {where:.0%} of the path), safety capsules"
            f" {margin(coarse)[0] * 1e3:+.1f} mm |"
            f" path {len(path) * 0.002:.1f} s | took {took:.0f} s |"
            f" {'PASS' if ok else 'FAIL'}",
            flush=True,
        )
        q0 = path[-1]
    print(f"  holes passed: {passed} of {len(HOLES)}")
    print(f"  C5: {'PASS' if passed == len(HOLES) else 'FAIL'}")
    sys.exit(0 if passed == len(HOLES) else 1)


if __name__ == "__main__":
    main()
