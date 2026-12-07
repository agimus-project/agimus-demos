# agimus_demos_rviz_plugins

## X0Frame display

Shows where the MPC thinks a frame of the robot is. The display reads the OCP
state predictions of agimus_controller on `/mpc_debug`, computes the placement
of the selected frame with pinocchio and draws it as axes. agimus_controller
publishes `/mpc_debug` only when its `publish_debug_data` parameter is true.

The robot model is the one of the controller: the URDF from
`/robot_description` with every joint not in `moving_joint_names` locked at its
neutral value.

```bash
rviz2  # Add -> By display type -> agimus_demos_rviz_plugins/X0Frame
```

| Property | Default | Notes |
| --- | --- | --- |
| Topic | `/mpc_debug` | Best effort, as published by the controller. |
| Frame | – | Filled from the URDF frames. |
| Node index | 0 | OCP node drawn as axes, 0 is x0. |
| Robot Description Topic | `/robot_description` | |
| Free flyer | false | Must match the controller `free_flyer` parameter. |
| Model base frame | URDF root link | TF frame of the placements. Required with a free flyer. |
| Moving joints | empty | Empty: `moving_joint_names` of the *Moving joints node* (`linear_feedback_controller`). |
| Locked joints | Neutral (MPC model) | *Joint states*: measured values from `/joint_states` instead. |
| Length / Radius | 0.15 / 0.01 | Axes size. |
| Show horizon | true | Frame position at every node, as spheres from green (first node) to red (last node). |
| Sphere diameter | 0.01 | |
| Sphere alpha / end alpha | 0.5 / 0.05 | Opacity of the first / last horizon sphere. |
| Show reference | true | Reference of x0: the `/mpc_input` message whose id is `MpcDebug.trajectory_point_id`. |
| Reference source | Auto | *Auto*: `ee_inputs` pose for an MPC end effector, else FK of `q`. |
| Reference alpha | 0.4 | Opacity of the reference axes. |
| Show reference horizon | true | Reference at every OCP node, as cubes. Node offsets come from `ocp.dt_factor_n_seq` of the *Controller node* (`agimus_controller_node`). |
| Show ghost robot / Ghost alpha | true / 0.3 | Robot in the x0 reference configuration. |

### Tests

`test/test_x0_frame_model.cpp` checks the state to configuration mapping and
the OCP node offsets on a small URDF.
