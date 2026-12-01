"""Make ROS 2 workspaces importable from the HPP environment (and vice versa).

Configurable version of the `sys.path` hack of agimus_demo_07_fixed_tiago_pro_deburring
(hpp/orchestrator.py, scripts/force_sensor_filter.py), which hard-coded
`/home/gepetto/ros2_ws` and `/home/gepetto/agimus_deps_ws`.

`AGIMUS_EXTRA_WS` is a colon separated list of workspace roots. For every root,
`<root>/install/*/lib/python3*/site-packages` is prepended to `sys.path`.
When the variable is not set, the gepetto workspaces are used, so the behavior
on the gepetto machine is unchanged. Set it to an empty string to disable.
"""

import glob
import os
import sys

DEFAULT_EXTRA_WS = "/home/gepetto/ros2_ws:/home/gepetto/agimus_deps_ws"


def extra_workspaces() -> list[str]:
    value = os.environ.get("AGIMUS_EXTRA_WS", DEFAULT_EXTRA_WS)
    return [ws for ws in value.split(":") if ws]


def setup_extra_python_paths() -> list[str]:
    """Prepend site-packages of extra workspaces to `sys.path`.

    Returns:
        list[str]: Paths that were added.
    """
    added = []
    for ws in extra_workspaces():
        pattern = os.path.join(ws, "install", "*", "lib", "python3*", "site-packages")
        for path in sorted(glob.glob(pattern)):
            if path not in sys.path:
                sys.path.insert(0, path)
                added.append(path)
    return added
