#!/usr/bin/env python3
"""
Pylone localization via manual pointing.

Asks the operator to enable gravity compensation via the PAL configuration
panel, then point the gripper tip at 3 known holes of the pylone, and
estimates the pylone pose using FK + SVD registration.

Usage:
    python3 localize_pylone.py
    python3 localize_pylone.py --holes hole_right_00 hole_right_50 hole_right_59
    python3 localize_pylone.py --output /tmp/pylone_pose.yaml
"""

import argparse
import os
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

_PKG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
# Handles of the pylone are defined in the Panda demo.
try:
    from ament_index_python.packages import get_package_share_directory

    PYLONE_SRDF = os.path.join(
        get_package_share_directory("agimus_demo_07_deburring"),
        "environment",
        "pylone.srdf",
    )
except Exception:
    PYLONE_SRDF = os.path.join(
        _PKG_DIR, "..", "agimus_demo_07_deburring", "environment", "pylone.srdf"
    )
DEFAULT_OUTPUT = os.path.join(_PKG_DIR, "config", "pylone_pose.yaml")

EE_LINK = "gripper_right_tool_holder"

DEFAULT_HOLES = ["hole_right_00", "hole_right_50", "hole_right_59"]
DEFAULT_TOOL_OFFSET = 0.016  # meters, along Z axis of gripper_right_tool_holder


def parse_pylone_holes(srdf_path: str) -> dict[str, np.ndarray]:
    holes = {}
    for handle in ET.parse(srdf_path).getroot().findall("handle"):
        position = handle.find("position")
        if position is not None:
            holes[handle.get("name")] = np.array(
                list(map(float, position.get("xyz").split()))
            )
    return holes


def wait_for_message(node: Node, msg_type, topic: str, qos, timeout: float):
    """Returns the first message received on `topic`, None after `timeout`."""
    received = []
    sub = node.create_subscription(msg_type, topic, received.append, qos)
    start = time.time()
    while not received and time.time() - start < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    return received[0] if received else None


def get_urdf(node: Node, timeout: float = 10.0) -> str:
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    msg = wait_for_message(node, String, "/robot_description", qos, timeout)
    if msg is None:
        raise RuntimeError(f"Timed out after {timeout}s waiting for /robot_description")
    return msg.data


def get_joint_state(node: Node, timeout: float = 5.0) -> JointState:
    msg = wait_for_message(node, JointState, "/joint_states", 10, timeout)
    if msg is None:
        raise RuntimeError("Could not read /joint_states")
    return msg


def fk_tool_tip(
    model: pin.Model, joint_state: JointState, tool_offset: float
) -> np.ndarray:
    """Position of the tool tip in the robot base frame."""
    data = model.createData()
    q = pin.neutral(model)
    for name, position in zip(joint_state.name, joint_state.position):
        for joint_name in [name, f"tiago_pro/{name}"]:
            if model.existJointName(joint_name):
                q[model.joints[model.getJointId(joint_name)].idx_q] = position
                break
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    frame_id = model.getFrameId(EE_LINK)
    if frame_id == model.nframes:
        raise RuntimeError(f"Frame '{EE_LINK}' not found in model")
    T_ee = data.oMf[frame_id]
    return (T_ee.translation + T_ee.rotation @ np.array([0.0, 0.0, tool_offset])).copy()


def measure_tool_tip(node: Node, model: pin.Model, tool_offset: float) -> np.ndarray:
    input("      → Press Enter when ready …")
    return fk_tool_tip(model, get_joint_state(node), tool_offset)


def check_conditioning(
    points: np.ndarray, label: str, min_spread: float = 0.02
) -> None:
    """Rejects collinear points, which leave the rotation around their line free."""
    s = np.linalg.svd(points - points.mean(axis=0), compute_uv=False)
    if s[1] < min_spread or s[1] / s[0] < 0.1:
        raise ValueError(
            f"{label} points are (nearly) collinear: singular values "
            f"{np.round(s, 4).tolist()} m. Choose holes spanning two directions."
        )


def estimate_pose_svd(
    p_base: np.ndarray, p_pylone: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    c_base = p_base.mean(axis=0)
    c_pylone = p_pylone.mean(axis=0)
    H = (p_base - c_base).T @ (p_pylone - c_pylone)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, 1.0, np.linalg.det(U @ Vt)])
    R = U @ D @ Vt
    t = c_base - R @ c_pylone
    return R, t


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Localize pylone via manual pointing.")
    parser.add_argument(
        "--holes",
        nargs=3,
        default=DEFAULT_HOLES,
        metavar="HOLE",
        help=f"3 hole names from pylone SRDF (default: {DEFAULT_HOLES})",
    )
    parser.add_argument(
        "--output",
        default=DEFAULT_OUTPUT,
        help=f"Path to write result YAML (default: {DEFAULT_OUTPUT})",
    )
    parser.add_argument(
        "--tool-offset",
        type=float,
        default=DEFAULT_TOOL_OFFSET,
        help=f"Tool length along Z of {EE_LINK} (default: {DEFAULT_TOOL_OFFSET} m)",
    )
    parser.add_argument(
        "--check-hole",
        default=None,
        help="Hole outside the fit pointed after it to validate the result.",
    )
    parser.add_argument(
        "--max-distance-error",
        type=float,
        default=0.005,
        help="Max mismatch [m] between measured and model hole distances.",
    )
    return parser.parse_args()


def main():
    args = parse_args()

    all_holes = parse_pylone_holes(PYLONE_SRDF)
    for h in args.holes:
        if h not in all_holes:
            print(f"ERROR: hole '{h}' not found in {PYLONE_SRDF}")
            print(f"Available holes: {sorted(all_holes.keys())}")
            sys.exit(1)
    p_pylone = np.array([all_holes[h] for h in args.holes])
    try:
        check_conditioning(p_pylone, "Selected hole")
    except ValueError as e:
        print(f"ERROR: {e}")
        sys.exit(1)
    if args.check_hole is not None and args.check_hole not in all_holes:
        print(f"ERROR: check hole '{args.check_hole}' not found in {PYLONE_SRDF}")
        sys.exit(1)

    rclpy.init()
    node = rclpy.create_node("pylone_localization")

    print("Fetching robot URDF …")
    model = pin.buildModelFromXML(get_urdf(node))

    input(
        "\nEnable gravity compensation on the right arm via the PAL configuration panel,"
        "\nthen press Enter to start pointing …\n"
    )

    p_base = np.zeros((3, 3))
    for i, hole_name in enumerate(args.holes):
        xyz = np.round(all_holes[hole_name], 3).tolist()
        print(f"[{i + 1}/3] Point gripper at hole '{hole_name}'  (pylone frame: {xyz})")
        p_base[i] = measure_tool_tip(node, model, args.tool_offset)
        print(f"      Measured position: {np.round(p_base[i], 4).tolist()}\n")

    # The pointed holes have to be at the same distances as in the model.
    for i, j in ((0, 1), (0, 2), (1, 2)):
        d_meas = np.linalg.norm(p_base[i] - p_base[j])
        d_model = np.linalg.norm(p_pylone[i] - p_pylone[j])
        if abs(d_meas - d_model) > args.max_distance_error:
            raise RuntimeError(
                f"Distance {args.holes[i]}-{args.holes[j]} measured {d_meas:.4f} m, "
                f"model {d_model:.4f} m: wrong hole pointed or tool offset."
            )
    check_conditioning(p_base, "Measured")

    R, t = estimate_pose_svd(p_base, p_pylone)

    residuals = [np.linalg.norm(R @ p_pylone[i] + t - p_base[i]) for i in range(3)]
    quat = pin.Quaternion(R)
    quat_xyzw = [quat.x, quat.y, quat.z, quat.w]

    print("\n=== Pylone pose in base_link frame ===")
    print(f"position (x, y, z):  {np.round(t, 4).tolist()}")
    print(f"quaternion (x,y,z,w): {[round(v, 6) for v in quat_xyzw]}")
    print(f"residuals (m):        {[round(r, 5) for r in residuals]}")
    print(f"mean residual (m):    {np.mean(residuals):.5f}")

    if args.check_hole is not None:
        print(f"\nPoint gripper at check hole '{args.check_hole}'")
        p_check = measure_tool_tip(node, model, args.tool_offset)
        err = np.linalg.norm(R @ np.asarray(all_holes[args.check_hole]) + t - p_check)
        print(f"check hole error (m): {err:.5f}")
        if err > args.max_distance_error:
            print("ERROR: check hole error above tolerance, result NOT written.")
            sys.exit(1)

    result = {
        "pylone_x": round(float(t[0]), 4),
        "pylone_y": round(float(t[1]), 4),
        "pylone_z": round(float(t[2]), 4),
        "pylone_quat": [round(float(v), 6) for v in quat_xyzw],
    }
    with open(args.output, "w") as f:
        yaml.dump(result, f, default_flow_style=False)
    print(f"\nResult written to {args.output}")
    print("Restart bringup.launch.py to publish the new pylone pose (TF, environment).")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
