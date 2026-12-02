# Hardware readiness of the TIAGo Pro deburring demo

**Hardware motion is not validated yet.** The full sequence (two holes, tuck)
runs in Gazebo since 2026-12-02 (see below), with the startup, MPC interface,
preview and cancel failures fixed. Force tracking in contact, the MPC input
rate on the development computer and every robot check remain open. Reserve
the robot for interface checks, a spindle-isolated free-space run, and
finally contact after the corresponding tests pass.

The review used `agimus-demos` at `6c2e794`, the workspace's `agimus_controller`
at `4a012a2` and `linear-feedback-controller` at `ae1766d`. Record the installed
revisions on both computers when repeating the tests. The package's CMake test
block discovers lint dependencies. The behavioral tests below are acceptance
criteria to implement or run.

## Gazebo session 2026-12-02

Full sequence run in Gazebo (Harmonic, `tiago_pro_nix` Nix workspace): two holes
(`hole_right_25`, `hole_right_24`) then tuck, plain HPP (no OCP smoother),
force weights 0 (`--force-weight 0`), with and without force feedback. Items
ticked below were fixed and checked in this session (simulation only). The
robot checks of each item still apply.

```bash
ros2 launch agimus_demo_07_tiago_pro_deburring_ported bringup.launch.py \
  use_gazebo:=true use_rviz:=false gzclient:=False use_force_feedback:=false
ros2 run agimus_demo_07_tiago_pro_deburring_ported sequencer_node --force-weight 0 --no-spindle
```

Results (last runs):

- Two holes + tuck complete, controllers handed back to `arm_right_controller`.
  Reference stream continuous, joint speed <= 0.5 rad/s; measured peak
  0.64 rad/s without force feedback.
- Gain scheduling: free 250/50 -> blend -> insertion/deburring 1500/300 ->
  blend -> free, `w_force` 0 as requested.
- Force reference direction: anti-parallel to tool +Z (cos -1.000), 3 N then
  8 N, unloaded to 0 at <= 5 N/s.
- Measured force direction: pushing the tool with a known world force
  (Gazebo ApplyLinkWrench) gives the same world aligned force on
  `sensor_with_force` (cos +1.000, 15.0 N for 15 N): the filter output is the
  force of the environment on the tool, as the soft contact OCP expects.
- Cancel at 5 N force reference during deburring: CANCELED, held reference
  still, force unloaded 5 -> 0 N at 4.95 N/s, MPC queue cleared, no spindle
  restart, 0.06 rad residual travel.
- Tracking: static tool error ~30 mm in simulation. Gazebo models 1 Nm
  Coulomb friction on the arm joints, the LFC feedback at that error is
  1-2 Nm (K_pos 35-65 Nm/rad): stick-slip, with catch-ups up to 1.4-1.7 rad/s
  after large lags (tuck). Not tuned (MPC gains unchanged); the tool does not
  reach the hole, so contact / force tracking was not exercised.

Fixes beyond the items below:

- MPC streaming. agimus_controller_node plays references back by time
  (`id * ocp.dt`) and drops the points already in the past. The planner now
  ties the ids to its ROS clock (lead between `ocp_buffer_size / 5` and
  `ocp_buffer_size` points), streams hold points while execution is paused,
  and jumps ids forward after a stall instead of letting the MPC skip
  trajectory points. Before, the MPC executed compressed trajectory segments
  (up to 2 rad/s).
- MPC input starvation (simulation). At `rate: 200` one solve takes ~15 ms,
  the single threaded executor took `/mpc_input` slower than 200 points/s, the
  subscription queue saturated (~5 s late) and dropped references.
  `config/agimus_controller_simu_params.yaml` sets `rate: 50` (about the
  achieved rate) and `config/deburring_path_planner_simu_params.yaml` a 2 s
  lead. **Check on the development computer**: compare `trajectory_point_id`
  of `/mpc_debug` with the ids sent on `/mpc_input` (constant lead, 4 ids per
  solve at 50 Hz, no gaps).
- HPP paths retimed with a quintic time law so no joint exceeds
  `max_joint_velocity` (joint 6 reached 1.48 rad/s). Joins start from the
  reference held by the MPC (a 0.13 rad step otherwise). Pregrasp samples are
  only accepted if the grasp projects. Start configurations within 1e-3 rad
  past a joint limit are clamped.
- LFC: `contact_force_feedback.n_directions: 3`, `wrench_indices: [0, 1, 2]`
  in both overrides (the MPC sends a 6 x 15 gain; the LFC aborted on a 6 x 12
  expectation).
- Force filter: non finite samples ignored, contact dropped after
  `wrench_timeout` (0.1 s) without wrench, state valid only once every joint
  of the chain to the sensor was measured. Simulation override
  `config/force_sensor_filter_simu_params.yaml` (Gazebo sign, simulated tool
  inertia).
- Spindle activation failure stops the sequencer (`--no-spindle` for the
  simulation, whose environment lacks velocity/effort controllers).
- Launch: `ft_sensor_right:=ati`, joint states remapped to
  `/dynamic_joint_states` in Gazebo, effort joint trajectory controller for
  joint 7 in Gazebo.

Outside this package (same workspace): `agimus_controller` trajectory weights
equality on dictionaries of arrays; `pal_urdf_utils` ATI tool link mounted on
the sensor link (same frames, the Gazebo sensor now measures the tool loads);
`launch_pal` launch arguments under Python 3.14.

Still open: S-curve on the execution clock, OCP smoother terminal weights,
insertion start from an imperfect measured pose, force reference reaching
the solver in contact, stale wrench test with a stopped publisher, spindle
timing (no spindle controller in this simulation), and every robot check.

## Regressions to close first

- [x] **HPP startup.** Construct `TiagoHPPPlanner` with the shipped SRDF,
  `handles: [hole_right_25]` and the TIAGo URDF. In pyhpp 9.2.0,
  `_setup_model` calls `robot.handles().keys()` and raises `AttributeError`
  before building the graph. Use the binding's map API and cover named,
  missing and wildcard handles. Pass when the default graph builds, HPP
  finds the pregrasp and grasp, and both approach and tuck sample to finite
  six-joint paths. An isolated lookup of the configured handle allowed both
  paths to run from the fixed demo's URDF snapshot with its PAL ATC mesh paths
  resolved locally. Repeat with the installed planner and live description.
- [x] **MPC buffer discovery.** The MPC offers best effort on `/mpc_buffer_size`.
  The planner requests the reliable default via subscription depth `10`.
  Humble's Cyclone DDS compatibility check returns `ERROR` for this pair.
  The initialization watchdog waits for the first size, including a valid zero.
  Test with the production publisher QoS. Pass when the planner receives zero,
  accepts a paused goal, and starts publishing references only after approval.
  Inspect both endpoints with `ros2 topic info -v /mpc_buffer_size`.
- [x] **First control message.** With six moving joints and three augmented
  force components, the OCP state has 15 entries. The MPC publishes the solver
  gain directly. The common hardware config sets
  `contact_force_feedback.n_directions: 0`, so the LFC allocates a 6 × 12
  gain. Its message converter asserts matching dimensions in assertion-enabled
  builds. Capture the first `feedback_gain.layout` on `/control` in simulation
  and compare it with the installed LFC's expected shape before connecting the arm.
  Exercise the intended joint/force feedback configuration through the real
  message converter, including finite feedforward and correctly ordered columns.
- [ ] **Force reference reaches the solver.** With contact active and identical
  poses, feed a 3 N and then an 8 N point into the actual OCP update. In the
  reviewed controller, `DAMSoftContactAugmentedFwdDynamics.update` disables the
  force cost and zeros `f_des` and `f_weight` for both. The planner still
  publishes both targets. For the advertised force-tracking demo, require the
  running model to use each requested force and nonzero weight, followed by
  measured tracking and unloading in a contact simulation. A correct plot of
  `/mpc_input` alone cannot establish this.
- [x] **Operator approval.** At the execution prompt, try `n`, `no`, invalid
  input, EOF and Ctrl-C. `check_for_yes` accepts `no` and every input except
  the single letter `n` after lowercasing. The preview's `finally` calls
  `set_execution_paused(False)` even when input is interrupted, before teardown
  cancels. Require explicit approval for motion. On decline, error or interrupt,
  observe zero new motion or spindle-start references from the previewed goal,
  including while replanning. Check RViz against `ros2 topic list -t`. The
  planner creates relative `hpp_path` and `target_pose` topics, which resolve
  to `/hpp_path` and `/target_pose` in the default root namespace.
- [x] **Cancel with work in flight.** Delay planning, cancel a paused preview,
  then separately cancel during insertion and at nonzero contact force with
  the MPC FIFO populated. The cancel callback clears only the planner deque.
  Its hold copies the last *published* point, including force and any spindle
  event. Planning can append points after cancel. The execute loop can report
  success when the deque shrinks to one before it observes cancellation.
  Require a terminal canceled result, no subsequent motion from that goal,
  a verified force-unload/hold response and no later spindle restart. Check
  references already queued in the MPC. Measure stop latency and travel.
  Also exercise a direct, initially unpaused action with a forced insertion
  planning failure. The streaming timer can consume a partial plan while the
  action thread is still building it. Require the failed goal to send no motion.
- [x] **Completion and the next goal.** Run `hole_right_25` through retraction,
  then tuck in the same process. Delay MPC consumption at the handoff. The
  planner reports success on local dequeue, so the final samples can still be
  downstream when the sequencer restores controllers. Require the measured end
  pose to settle before handoff. The next free-motion goal also compares a
  deep copy of the held weights with the new weights. With the shipped weights,
  the controller's equality operator compares dictionaries of NumPy arrays
  and raises `ValueError` (“truth value of an array … is ambiguous”). Cover
  identical and changed weights, with a successful blend when they differ.

## Motion-planning math

These are offline reference trajectories. The probes used the fixed demo's
TIAGo URDF snapshot, Pinocchio 4.1, the shipped pylone pose, and the 5 ms
planner timestep. The HPP runs used pyhpp 9.2 with the isolated handle lookup
described above. The insertion and retraction generators ran as shipped.

**Nominal geometry.** With zero tool correction, the displacement from
pregrasp to grasp should equal the SRDF clearance times handle +X expressed in
the base frame. For `hole_right_25` this was approximately
`[49.417, -7.603, 0.346]` mm. For `hole_left_25` the vector reversed. Both
had length 50 mm and aligned with tool +Z. One tuck-to-right-hole plan had
a 0.052 mm pregrasp FK error and a 0.161 mm HPP grasp error. Insertion and
retraction each had 354 samples. With the default force profile the generated
8 N reference was along tool −Z in base coordinates and ended at zero.
Measured force sign and physical cutter depth still require calibration.

### Regressions before hardware motion

- [ ] **Start insertion from the measured pose.** The first reference combines
  the supplied joints with the theoretical pregrasp pose. The next sample
  solves IK on the theoretical line. `max_line_error` skips the first sample
  and only measures translation. Starting 2 mm sideways along pregrasp +X
  with the same orientation gave **0.99 rad/s on the first step** and a
  reported maximum error below 0.00005 mm. Exercise this with an
  insertion-only goal and with an imperfect approach endpoint. Require the
  first FK pose, tool axis and measured joints to agree before insertion.
  Reject or replan an out-of-tolerance start. Check every sample, including
  sample zero, and validate non-contact link clearance along the join.
  [Insertion generator](agimus_demo_07_tiago_pro_deburring_ported/planner/trajectory_generators/grasp_trajectory.py)
- [x] **Reject infeasible IK.** The local Jacobian agreed with finite differences
  at tuck (largest entrywise difference below `6e-9`). The solver still returns
  clipped joints when its iteration budget expires. A target displaced 3 m
  along base X from tuck returned a configuration with a 3.20 m residual.
  Require finite joint positions, separate translation and angular residual
  checks, and bounded step size before accepting a trajectory. Include a target
  at a joint limit and one with an unreachable tool orientation.
  [IK solver](agimus_demo_07_tiago_pro_deburring_ported/planner/trajectory_generators/utils.py)
- [ ] **Check the S-curve on the execution clock.** For 50 mm at the defaults,
  sampled peaks were 0.0567 m/s, 0.0698 m/s² and 0.993 m/s³. Changing only
  `linear_vel` to **0.025 m/s** produced **0.274 m/s² and 54.9 m/s³** near
  the end, above the requested 0.07 m/s² and 1 m/s³. The discrete jerk
  integration, normalization and clipping can flatten the final samples
  abruptly. Check the three finite differences of the positions that will
  actually be sent, including the stationary points on both sides. Cover
  short moves and moves with a constant-speed segment. Sampling the analytical
  jerk phases with continuous position, velocity and acceleration at the
  boundaries would avoid clipping the integrated path.
- [ ] **Validate joint and Cartesian references together.** The initial joint
  join changes `q` while publishing zero `qdot`. Stage joins interpolate
  the joint vector and tool pose independently, so FK of an intermediate
  vector can disagree with the simultaneously requested pose. A pure
  rotation passed to the insertion generator also returns one unchanged
  sample (tested with 0.2 rad). Check FK, angular change and derivatives
  across each join. In four unsmoothed HPP approaches, peak joint speeds
  ranged from 0.385 to 0.628 rad/s. The configured 0.5 rad/s applies to
  joins/interpolation. HPP's slowdown factor alone gives no such ceiling.
  If 0.5 rad/s is the commissioning limit, retime and recheck the complete
  path, including any cached replay.
  [Planner joins](agimus_demo_07_tiago_pro_deburring_ported/planner/deburring_path_planner.py)
- [x] **Use the same tool correction in both planners.** The schema defines
  `tool_offset_correction` in the rotated handle frame. The Cartesian
  composition applies it in the original handle axes, and HPP receives a
  zero translation. A 10 mm correction along rotated +Z therefore differs
  by 14.1 mm from the documented Cartesian target for the default rotation.
  The shipped correction is zero. Before applying a measured offset, check
  HPP and Cartesian FK against an independently computed cutter-tip target
  on both faces, including the 5 mm grasp mismatch gate.
- [x] **Reject degenerate localization.** With exact data, the default three
  pointing holes recover the known rigid transform. Using `hole_right_00`,
  `01` and `02` instead gives three collinear points. On the same fixture the
  fit residual was effectively zero but the predicted `hole_right_25` was
  **182 mm off**. Require two independent directions in the centered point
  sets, reject poorly conditioned triples, and validate a hole outside the
  fit. [Point registration](scripts/localize_pylone.py)

### Additional parameter and smoother cases

- For force ramps, use a target between discrete force increments. At
  8.0125 N with a requested 5 N/s unloading rate, the measured reference
  decrement reached 7.5 N/s. `abs(ceil(negative_duration_in_steps))` rounds
  the descending segment down. Check `abs(Δf) / dt` across segment boundaries
  as well as the final zero. [Force profile](agimus_demo_07_tiago_pro_deburring_ported/planner/trajectory_generators/metal_deburring_trajectory.py)
- With the optional OCP smoother, 200 state samples imply 199 controls. The
  optimizer selects terminal weights at index 198 and uses running weights
  for the actual terminal state at index 199. The separate terminal pose
  constraints still target the final pose. Verify the last state's weights
  and constraints and reject unsuccessful or infeasible solves before
  resampling. The path generator currently discards the returned KKT norm.
  [TIAGo optimizer](agimus_demo_07_tiago_pro_deburring_ported/planner/ocp/tiago_ocp_smoother.py)

## Development workstation and Gazebo

Build from a sourced ROS workspace. Run the simulation on a ROS domain isolated
from the robot. Save the build/test results and run the behavioral cases against
the installed nodes.

```bash
pkg=agimus_demo_07_tiago_pro_deburring_ported
colcon build --symlink-install --packages-up-to "$pkg"
source install/setup.bash
colcon test --packages-select "$pkg"
colcon test-result --verbose
ros2 launch "$pkg" bringup.launch.py use_gazebo:=true use_rviz:=true
```

In a second sourced terminal on the simulation domain, inspect the endpoints
and controller ownership. Once the simulated controllers are active, expect a
buffer-size sample even before the first goal. After approving the first
simulated free motion, inspect the gain layout.

```bash
ros2 topic info -v /mpc_buffer_size
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 param get /linear_feedback_controller moving_joint_names
ros2 param get /linear_feedback_controller contact_force_feedback.n_directions
ros2 topic echo /mpc_buffer_size --once --qos-reliability best_effort
ros2 topic echo /control --field feedback_gain.layout --once --qos-reliability best_effort
```

- [ ] **Bringup.** Check that pyhpp, Pinocchio, rclpy, agimus_msgs and the MPC
  import in the same compatible environment. Check the filter's Pinocchio C++
  headers on the deployment build. Verify the four description subscriptions
  after remapping, the tool and F/T frames, and the same pylone pose in Gazebo,
  TF, HPP and the MPC environment. Check a second TIAGo demo using the shared
  launch file with its default LFC override.
- [ ] **Joint state and planning.** Supply permuted joint names, missing
  positions, NaNs and stale samples. `_get_remapped_joints` prefers
  `absolute_position` but silently returns zero for a named joint with only
  velocity. Require fresh finite positions for all six joints. Compare the
  measured torso, left arm and joint 7 with the planner's locked posture.
  Exercise an unreachable target and an offset pregrasp. `ArmIK.solve` returns
  its last iterate on exhaustion, and the insertion generator only logs the
  line error. Require agreement of FK and requested pose along the entire
  insertion and retraction, bounded joint speeds, and collision clearance for
  the non-contact links, including interpolated joins. Verify the existing
  5 mm HPP grasp mismatch rejection separately. The shipped OCP declares its
  terminal collision constraints inactive. Check clearance on the sampled path.
- [x] **Controller ownership and recovery.** Save `ros2 control list_controllers`
  and `ros2 control list_hardware_interfaces` before activation, after each
  switch and after teardown. Verify the six LFC joints in order and the JSE
  interfaces. In Gazebo check the six effort passthroughs and the handover of
  joint 7 from its passthrough to its position controller. Start twice, reject
  the spindle switch, and fail the joint 7 positioning goal partway through.
  Today spindle activation only warns and teardown ignores the arm switch's
  exit code. Pass when failures prevent deburring and the final listed owners
  are the original arm and spindle effort controllers, with LFC, JSE and the
  joint 7 controller inactive.
- [ ] **Stream and spindle timing.** During a full run, inspect consecutive
  `/mpc_input` IDs, the tool pose in `ee_inputs[0]`, six joint values in LFC
  order, zero force in free motion and the buffer target of 100 at 5 ms/point.
  Pause the simulation clock with a spindle event pending and delay consumer
  feedback. The planner uses wall-clock timers and estimated FIFO depth.
  Compare speed commands and measured speed against executed insertion, force
  unloading and retraction. Require a stationary spindle throughout preview
  and free motion, and a stop before retraction.
- [ ] **Force input loss.** With synthetic inputs, complete the 50-sample
  unloaded bias, establish contact, then stop only the wrench publisher while
  continuing `/sensor`. Repeat with stale or incomplete joint state.
  `sensor_cb` republishes the cached wrench indefinitely and `js_cb` marks
  state available even when no usable position was updated. Require stale
  data to be detectable and contact motion to be inhibited or stopped within
  the chosen timeout. Verify no contact start during bias or fast free motion.

## Commissioning on the robot

Record the robot/tool configuration, controller versions, pose YAML and
controller states for each run. Agree the allowable tracking error, contact
force, stop time and travel for the fitted tool and workpiece before motion.
Use the site's independent stop for any excursion. Run fault injection on the
simulator first.

1. **Stationary inspection.** Confirm the intended controller manager on the
   robot's ROS domain and the four local/remote parameter copies. On relaunch,
   verify effective parameters after unloading. Remote setup suppresses unload
   errors and ends that step with `true`. The common launch also opens a
   separate LFC/JSE activation prompt. Use the sequencer for the coordinated
   switch that includes joint 7. Check the measured base-to-pylone transform
   at an independent hole after localization. Check the installed cutter tip
   against FK, the pointing offset (default +16 mm along holder Z) and HPP's
   tool cylinder (along −Z).
2. **Spindle isolated, no workpiece contact.** Verify PAL accepts effort on
   joints 1–6 and position on joint 7 in the same arm. Check the reported
   `moving_joint_names`, all collision pair names including the joint 7
   capsule, and actual joint 7 within its configured 0.01 rad goal tolerance.
   With a clear approach, exercise a free-motion-only goal
   (`do_plan=true`, `do_insertion=false`), hold, cancel and restore controller
   ownership. The normal sequencer hole goal includes insertion. Verify actual
   tracking, stop distance and torque against the agreed limits.
3. **Force and spindle separately.** With the arm still and tool unloaded,
   verify the live `wrist_right_ft_sensor_link`, raw topic rate and QoS. The
   filter assumes 1 kHz for its 18 Hz cutoff and subscribes to
   `/ft_sensor_right_controller/wrench`. The workspace's PAL
   `ft_broadcaster.yaml` configures a 100 Hz broadcaster. Identify the
   installed publisher with `ros2 topic list -t`, inspect its endpoints and
   measure its rate before setting the filter coefficients. Check gravity
   compensation at several orientations and compare a known load with the signed world-aligned
   reference `R_tool * [0, 0, -f]` using the localized frame. Check engagement
   above 6 N and release below 4 N on sensor-local Z. In a separate unloaded
   spindle trial verify actual speed, direction and stop.
4. **Supervised contact.** After the force-consumption and interruption tests
   pass, run one localized hole. Record measured versus commanded force during
   the 3 N and 8 N stages, unloading to zero before retraction, joint 7 hold
   under spindle torque, solver timing and the settled tuck. Stop if a limit is
   exceeded. Verify arm and spindle ownership after exit.

Use `ros2 run agimus_demo_07_tiago_pro_deburring_ported record_rosbag.sh` for
the MPC, force and spindle command streams. Also capture `/joint_states`,
`/joint_torque_state_broadcaster/dynamic_joint_states`, actual spindle feedback
and action results. Check topic names and message counts with `ros2 bag info`.
Save the controller snapshots and measured extrema with the bag.

## Optional modes and improvements

- Collect a short, spindle-isolated run as a regression fixture. Replaying the
  synchronized joint states and raw wrench offline would allow a filter or
  calibration change to be checked against the same no-contact and contact
  intervals without using robot time.
- Keep precomputed replay off for first commissioning. Files are keyed only by
  previous and next handle. Test a changed pylone pose, different starting
  joints and a changed tool model against an existing cache. Require a fresh
  plan or validated path including its join before replay. Check cache
  writability and speed/acceleration limits at the requested replay scale.
- With `smooth_with_ocp:=true`, solve with the six-joint model, verify the arm
  3/5/7 capsules and pylone geometries, and compare the terminal FK, joint
  limits and clearance with the unsmoothed path. With `use_viser:=true`,
  exercise concurrent preview and planning. Measure wildcard graph build time
  only if expanding beyond the configured hole.

## Earlier sandbox evidence

The original port recorded checks of reduced-model kinematics on a URDF
snapshot, linear insertion and force-profile generation, the C++ filter with
fake inputs, generated planner parameters, streaming to a simulated consumer,
and the joint 7 controller on mock ros2_control hardware. It also recorded a
local build, launch-description loading, and shutdown on failed reachability or
SSH checks. Full Gazebo execution and physical robot acceptance remain open.
