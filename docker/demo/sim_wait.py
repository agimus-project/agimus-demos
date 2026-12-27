"""Wait until the simulated clock has advanced by SECONDS (wall limit LIMIT).

usage: sim_wait.py SECONDS LIMIT
"""

import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def main():
    seconds, limit = float(sys.argv[1]), float(sys.argv[2])
    times = []
    rclpy.init()
    node = rclpy.create_node("osrr_sim_wait")
    node.create_subscription(
        Clock,
        "/clock",
        lambda m: times.append(m.clock.sec + 1e-9 * m.clock.nanosec),
        qos_profile_sensor_data,
    )
    end = time.time() + limit
    while time.time() < end and (not times or times[-1] - times[0] < seconds):
        rclpy.spin_once(node, timeout_sec=1.0)
    done = bool(times) and times[-1] - times[0] >= seconds
    print(
        f"[sim_wait] simulated {times[-1] - times[0] if times else 0:.1f} s, ok={done}"
    )
    sys.exit(0 if done else 1)


if __name__ == "__main__":
    main()
