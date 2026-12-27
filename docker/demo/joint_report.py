"""Demo 07: speed of joint 7, and drift of the tool before the force ramp.

usage: joint_report.py RECORDING.npz ...

Between the insertion and the force ramp (4 s) the position weight is blended to
zero and there is no force reference yet. No limits: this only describes a run.
"""

import sys

import numpy as np

from evaluate import BUFFER_DELAY, HOLES, TOOL, Run, handles, rms


def report(run):
    model, known = run.models().robot_model, handles()
    refs = run.data["refs"]
    used = refs[:, 1] + BUFFER_DELAY
    force = np.linalg.norm(refs[:, 16:19], axis=1)
    w_force, w_position = refs[:, 19:22].max(1), refs[:, 22]
    level = w_position.max()
    _, tool = run.poses(model, TOOL)
    speed = np.abs(run.dq[:, 6])
    after = run.t > used[np.argmax(w_position >= level)]
    print(
        f"  joint 7 above 2 rad/s for {np.mean(speed[after] > 2) * 100:.1f} % of the"
        f" time after the first insertion, largest {speed[after].max():.2f} rad/s"
    )
    on = (force > 0.999 * force.max()) & (w_force > 0)
    edges = np.flatnonzero(np.diff(np.r_[0, on.astype(int), 0]))
    for name, a, b in zip(HOLES, edges[::2], edges[1::2] - 1):
        handle, _ = known[name]
        axis = handle.rotation[:, 0]
        ramp = a - 1
        while ramp > 0 and force[ramp] > 0:
            ramp -= 1
        inserted = ramp
        while inserted > 0 and w_position[inserted] < level:
            inserted -= 1
        free = (run.t >= used[inserted]) & (run.t <= used[ramp])
        offset = tool[free] - handle.translation
        lateral = np.linalg.norm(offset - np.outer(offset @ axis, axis), axis=1) * 1e3
        pressed = (run.t >= used[a]) & (run.t <= used[b])
        print(
            f"  {name:20s} {np.ptp(run.t[free]):.1f} s before the force ramp: lateral"
            f" {lateral[0]:.1f} -> {lateral[-1]:.1f} mm | force phase: joint 7 RMS"
            f" {rms(run.dq[pressed, 6]):.2f} rad/s"
        )


if __name__ == "__main__":
    for path in sys.argv[1:]:
        print(f"[joints] {path}")
        report(Run(path))
