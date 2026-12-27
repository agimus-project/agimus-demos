"""Record what the evaluation needs from a running Agimus demo into one .npz.

usage: recorder.py OUT.npz   (stops on SIGINT / SIGTERM)

Joint states and force samples carry the simulation stamps of their messages;
`clock` pairs simulated and wall time, which gives the real-time factor.
"""

import signal
import sys
import time

import numpy as np
import rclpy
from agimus_msgs.msg import MpcInput, MpcInputArray
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Int64, String

FORCE_FRAME = "ati_mini45_measurement_reference"
DESCRIPTIONS = (
    "robot_description_with_collision",
    "environment_description",
    "environment_description_with_collision",
)
JOINTS = [f"fer_joint{i}" for i in range(1, 8)]


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


class Recorder(Node):
    def __init__(self):
        super().__init__("osrr_recorder")
        self.rows = {k: [] for k in ("joints", "wrench", "refs", "clock", "buffer")}
        self.text = {}
        self.now = 0.0
        self.published = 0
        fast = QoSProfile(depth=5000, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=5000)
        sub = self.create_subscription
        sub(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        sub(JointState, "/franka/joint_states", self.on_joints, reliable)
        sub(
            WrenchStamped,
            "/force_torque_sensor_broadcaster/wrench",
            self.on_wrench,
            reliable,
        )
        sub(MpcInputArray, "/agimus_pytroller/mpc_input", self.on_array, fast)
        sub(MpcInput, "/mpc_input", self.on_input, fast)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name in DESCRIPTIONS:
            sub(String, f"/{name}", self.keeper(name), latched)
        sub(Int64, "/agimus_pytroller/buffer_size", self.on_buffer, reliable)

    def keeper(self, name):
        def keep(msg):
            self.text[name] = msg.data

        return keep

    def on_clock(self, msg):
        self.now = msg.clock.sec + 1e-9 * msg.clock.nanosec
        self.rows["clock"].append((self.now, time.time()))

    def on_joints(self, msg):
        index = [msg.name.index(j) for j in JOINTS]
        self.rows["joints"].append(
            [stamp(msg)]
            + [msg.position[i] for i in index]
            + [msg.velocity[i] for i in index]
            + [msg.effort[i] for i in index]
        )

    def on_wrench(self, msg):
        f, t = msg.wrench.force, msg.wrench.torque
        self.rows["wrench"].append((stamp(msg), f.x, f.y, f.z, t.x, t.y, t.z))

    def on_buffer(self, msg):
        self.rows["buffer"].append((self.now, msg.data))

    def on_array(self, msg):
        for point in msg.inputs:
            self.on_input(point)

    def on_input(self, m):
        """One reference point: count, publication time, q, pose, force, weights."""
        force, w_force, pose, w_pose = [0.0] * 3, [0.0] * 3, [np.nan] * 7, [0.0] * 6
        for item in m.ee_inputs:
            if any(item.w_pose) or len(m.ee_inputs) == 1:
                p, o = item.pose.position, item.pose.orientation
                pose, w_pose = [p.x, p.y, p.z, o.x, o.y, o.z, o.w], list(item.w_pose)
            if item.frame_id == FORCE_FRAME:
                g = item.force.force
                force, w_force = [g.x, g.y, g.z], list(item.w_force)[:3]
        self.published += 1
        q = list(m.q)[:7]
        self.rows["refs"].append(
            [self.published, self.now] + q + pose + force + w_force + w_pose
        )


def main():
    running = [True]
    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, lambda *_: running.clear())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Recorder()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    while running:
        executor.spin_once(timeout_sec=0.5)
    rows = {k: np.array(v) for k, v in node.rows.items()}
    np.savez_compressed(sys.argv[1], **rows, **node.text)
    print("[recorder]", {k: len(v) for k, v in node.rows.items()}, flush=True)


if __name__ == "__main__":
    main()
