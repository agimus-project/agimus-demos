# agimus_demos_plotjuggler_plugins

## Agimus MPC tails streamer

Online version of `plot_tails.py` of agimus_controller: streams the predicted
horizon of the MPC into PlotJuggler, next to the current state, the measured
state and the reference. agimus_controller publishes `/mpc_debug` only when its
`publish_debug_data` parameter is true.

```bash
ros2 run agimus_demos_plotjuggler_plugins plotjuggler                # position window
ros2 run agimus_demos_plotjuggler_plugins plotjuggler --with-torque  # + torque window
```

PlotJuggler only looks for ROS plugins in the `plotjuggler_ros` package; the
`plotjuggler` script of this package starts it with
`--plugin_folders <prefix>/lib/agimus_demos_plotjuggler_plugins/plotjuggler_plugins`
(extra arguments are passed to PlotJuggler).

Without `--layout`/`-l`, the script loads `layouts/mpc_tails.xml` (position
tracking); `--with-torque` opens a second window in parallel with
`layouts/mpc_tails_torque.xml` (torque tracking). Both have one plot per right
arm MPC joint, stacked (horizontal splits) in the same order, predictions drawn
as dots, and start the streamer with sim time: on load, accept starting the
streamer and *Create empty placeholders* (the series only exist once the MPC
runs). Colors follow agimus_controller `plot_mpc_results`:

| Window | Command (blue) | Measured (orange) | Reference (green) | Predictions |
| --- | --- | --- | --- | --- |
| position | | `x0` | `reference` (`MpcInput.q`, target configuration) | `prediction/node_*` |
| torque | `u0` | `measured` (joint states effort) | `reference` (`MpcInput.robot_effort`) | `prediction/node_*` |

`layouts/generate_layouts.py` writes both layouts (joints and number of OCP
nodes at its top).

The references are matched as in the X0Frame display of
`agimus_demos_rviz_plugins`: the `MpcInput` whose id is
`MpcDebug.trajectory_point_id`, buffered by id and cleared when the ids go
back. The state is laid out like the controller model: the URDF from
`/robot_description` reduced to `moving_joint_names`, in URDF order. Fixed base
only.

### Series

For every MPC moving joint, under
`agimus_mpc/{position,velocity,torque}/<joint>/`:

| Series | Source |
| --- | --- |
| `x0` / `u0` | First node of the OCP state (position, velocity) and control (torque) of every MPC iteration, i.e. the state the MPC started from and the torque it commanded. |
| `measured` | Joint states (position, velocity, effort). |
| `reference` | `MpcInput` matched to the iteration: `q`, `qdot`, `robot_effort`. |
| `prediction/node_<k>` | Node `k` of the predicted horizon, one MPC iteration every *Prediction period*. |

and `agimus_mpc/solver/` holds `kkt_norm`, `nb_iter`, `nb_qp_iter`,
`trajectory_point_id` and `reference_points_ahead` (buffered `MpcInput` ids
ahead of the current one).

Node `k` of a prediction is plotted at `t + horizon_indices[k] * ocp.dt`, with
`t` the reception time of the `MpcDebug` message and `horizon_indices` from
`ocp.dt_factor_n_seq` of the controller.

Old predictions are kept and every kept prediction is plotted over its full
horizon. A PlotJuggler series is a single curve sorted by time, so predictions
that overlap in time cannot share one: node `k` of every prediction goes to
`prediction/node_<k>` instead. These never overlap, and each node has its own
color hint, shaded as `plot_tails.py` (`Greys_r` from dark at node 0 to light
at the last node) and fading out (decreasing alpha). Plot them with the *Dots*
style.

### Options

| Option | Default | Notes |
| --- | --- | --- |
| MPC debug topic | `/mpc_debug` | Best effort, as published by the controller. |
| MPC input topic | `/mpc_input` | Empty: no reference. |
| Joint states topic | `/joint_states` | Empty: no measured state. |
| Robot description topic | `/robot_description` | |
| Moving joints node | `linear_feedback_controller` | Node holding `moving_joint_names`. |
| Controller node | `agimus_controller_node` | Node holding `ocp.dt` and `ocp.dt_factor_n_seq`. |
| Prediction period | 0.1 s | One prediction kept every period (10 per second, as `plot_tails.py`). |
| Use sim time | false | Time stamp the data with `/clock`. |

The options are saved in the PlotJuggler layout.

### Tests

`test/test_mpc_tails_model.cpp` checks the state layout, the reference
matching and the decimation of the predictions.
