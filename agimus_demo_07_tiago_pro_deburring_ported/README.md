# Demo 07 — TIAGo Pro deburring, planner ported from Panda

Deburring demo with TIAGo Pro (fixed base, right arm) running the planner logic of
[agimus_demo_07_deburring](../agimus_demo_07_deburring) (Panda) on the robot setup of
[agimus_demo_07_fixed_tiago_pro_deburring](../agimus_demo_07_fixed_tiago_pro_deburring):
same agimus_controller config and weights, same LFC setup (LFC on the robot, MPC
and planner on the development computer).

## Architecture

```
sequencer_node ──action──> deburring_path_planner_node (HPP via pyhpp)
                              │ MpcInput stream on /mpc_input (flow control on /mpc_buffer_size)
                              │ spindle speed on /gripper_right_forward_controller_vel/commands
                              v
                           agimus_controller_node (MPC) <── sensor_with_force <── force_sensor_filter_node (C++)
                              │ /control
                              v
                           linear_feedback_controller (on the robot)
```

Sequence for every hole (Panda demo logic):

1. HPP approach to the pregrasp (free motion, `follow_joint_trajectory` weights),
2. weight blend, linear S-curve insertion along the tool axis (`insert_retract_tool`),
3. weight blend, metal deburring force profile with the arm stationary and the
   spindle running (`deburring_motion`),
4. weight blend, linear retraction to the pregrasp.

At the end the operator is asked whether to tuck the arm (goal `tuck`, HPP free
motion to `tuck.right_arm`).

Differences with the Panda planner:

| | Panda | TIAGo (this package) |
|---|---|---|
| HPP API | CORBA (`hpp.corbaserver`) | `pyhpp`, model/graph from the fixed TIAGo demo |
| Deburring tool | rotation of the last arm joint | separate spindle on its own topic |
| Moving joints | 7 | 6: `arm_right_7_joint` locked in HPP, the planner and the MPC (removed from the LFC moving joints) |
| Handle rotation | full 6D | rotation around the tool axis left free |
| MPC | agimus_pytroller (`MpcInputArray`) | agimus_controller_node (`MpcInput`, monotonic `id`) |
| OCP time step | 0.002 s | 0.005 s |
| Weights / forces | Panda values | fixed TIAGo demo values, no nullspace cost |
| Force reference | world aligned `T_final * f` | same, on `wrist_right_ft_sensor_link` |
| Final motion | none | optional tuck |

Code reused unchanged from the Panda package (imported): trajectory generator /
smoother base classes, `BasicInterpolationSmoother`, `OCPSmoother` and
`TrajecotryOptimizer` (subclassed in `planner/ocp/tiago_ocp_smoother.py`, as it
hard-codes 7 joints). The pylone handles are read from the Panda
`environment/pylone.srdf`.

## Locked tool joint

The MPC takes its joints from the LFC parameter `moving_joint_names`. The LFC /
JSE parameters stay in `agimus_demos_common/config/tiago_pro`;
[config/lfc_override_params.yaml](config/lfc_override_params.yaml) (real robot)
and [config/lfc_override_simu_params.yaml](config/lfc_override_simu_params.yaml)
(simulation) only override the moving joints and interfaces to drop
`arm_right_7_joint`. They are loaded after the common files through the
`lfc_override_params_file` argument of `tiago_pro_common.launch.py`.

`arm_right_7_joint` is held by its own position controller,
[config/arm_right_7_joint_position_controller.yaml](config/arm_right_7_joint_position_controller.yaml)
(joint trajectory controller, spawned inactive by the launch file). The sequencer
activates it in the same switch as the LFC (in simulation it replaces the
`arm_right_7_joint_inertia_shaping_controller` passthrough), then drives the joint
to the value locked in the planner and MPC models (`locked_joints`, 0.0) before
planning. It also takes the reaction torque of the spindle around the tool axis.

## Build

Requires the dependencies of the fixed TIAGo demo ([control.repos](../control.repos))
and HPP with the `pyhpp` bindings (and optionally `pyhpp_viser`).

```bash
colcon build --symlink-install --packages-up-to agimus_demo_07_tiago_pro_deburring_ported
```

The planner imports `pyhpp` and ROS packages in the same process. Source the
HPP workspace in the same shell as the ROS workspace. If they are separate
Python environments, list extra workspace roots in `AGIMUS_EXTRA_WS`
(colon separated, default `/home/gepetto/ros2_ws:/home/gepetto/agimus_deps_ws`,
empty string disables it): their `install/*/lib/python3*/site-packages` are
added to `sys.path`.

## Simulation

```bash
# Terminal 1
ros2 launch agimus_demo_07_tiago_pro_deburring_ported bringup.launch.py use_gazebo:=true use_rviz:=true
# Terminal 2
ros2 run agimus_demo_07_tiago_pro_deburring_ported sequencer_node
```

## Real robot

Follow [README_real_robot.md](../agimus_demo_07_fixed_tiago_pro_deburring/README_real_robot.md)
of the fixed demo for the robot installation, cyclone config and pylone
localization (`scripts/localize_pylone.py` of this package writes this package's
`config/pylone_pose.yaml`). The manual copy of the LFC/JSE parameters to `/tmp` is not
needed anymore:

```bash
ros2 launch agimus_demo_07_tiago_pro_deburring_ported bringup.launch.py robot_ip:=<tiago ip>
```

With `robot_ip` set, the launch file first checks the robot is reachable and
ssh keys are exchanged with `pal@<robot_ip>`, copies the JSE / LFC parameters of
`agimus_demos_common/config/tiago_pro`, `config/lfc_override_params.yaml` and
`config/arm_right_7_joint_position_controller.yaml` to
`/tmp` on this computer (checked by the spawner) and on the robot (read by the
controller manager), unloads the LFC/JSE and tool joint controllers left from a previous run, and
only then spawns the controllers. Any failing step stops the launch.

## Sequencer

```bash
ros2 run agimus_demo_07_tiago_pro_deburring_ported sequencer_node [--hole NAME ...]
```

* asks to activate `linear_feedback_controller` + `joint_state_estimator` and
  `arm_right_7_joint_position_controller` (instead of `arm_right_controller`),
  drives `arm_right_7_joint` to its locked value, and activates the spindle
  velocity controller,
* for each hole of `WEIGHTED_HANDLES` (currently `hole_right_25`): sets the
  deburring force weight, plans with execution paused, shows the path in RViz
  (`/deburring_path_planner_node/hpp_path`) and Viser (`use_viser:=true`), asks
  for confirmation (`n` replans),
* asks whether to tuck the arm,
* on exit and on Ctrl-C: cancels the goal, stops the spindle and switches it back
  to its effort controller, then runs
  `ros2 control switch_controllers --activate arm_right_controller --deactivate linear_feedback_controller joint_state_estimator arm_right_7_joint_position_controller`.

## Recording

```bash
ros2 run agimus_demo_07_tiago_pro_deburring_ported record_rosbag.sh [output_name]
```

Records the force, MPC and LFC topics (see [scripts/record_rosbag.sh](scripts/record_rosbag.sh))
until Ctrl-C. Use PlotJuggler (`use_plotjuggler:=true`,
[plotjuggler/plotjuggler_view.xml](plotjuggler/plotjuggler_view.xml)) to inspect them.

## Precomputed trajectories

As in the Panda demo: with `use_precomputed_trajectories:=true`, trajectories
between two handles are saved to and loaded from `precomputed_trajectories/metal`
of the package share directory (`<previous handle>_to_<handle>.pickle`, including
`*_to_tuck`). `precomputed_replay_speed_scale` (> 1.0 is faster) scales their replay.

Holes have to be registered in the HPP graph:
`generators_params.hpp_generator.handles` in
[config/deburring_path_planner_params.yaml](config/deburring_path_planner_params.yaml)
(`['*']` registers all handles of the SRDF; building the graph takes longer).

## Launch arguments

| Argument | Default | Description |
|---|---|---|
| `use_force_feedback` | `true` | Force sensor filter + `sensor_with_force` input of the MPC |
| `smooth_with_ocp` | `false` | Refine HPP paths with the OCP smoother |
| `use_viser` | `false` | Viser viewer looping the last planned path |
| `use_precomputed_trajectories` | `false` | Save / reuse trajectories between handles |
| `precomputed_replay_speed_scale` | `1.0` | Replay speed of precomputed trajectories |

## Validation

The package has not run yet with HPP, Gazebo or the real robot. See
[VALIDATION.md](VALIDATION.md) for the checks still to do, in order, and what
has already been verified.
