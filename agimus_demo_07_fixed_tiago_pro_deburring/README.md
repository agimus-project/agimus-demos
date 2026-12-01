# Demo 07 — TIAGo Pro Deburring, Fixed Base (Whole Body MPC + HPP)

Deburring demo with TIAGo Pro in fixed-base configuration: the right arm approaches
a hole on the pylone, inserts the tool, then retracts. The mobile base does not move.

Motion planning is handled by **HPP** (Humanoid Path Planner) and execution by
the **agimus_controller** (Whole Body MPC).

---

## Architecture

```
HPP orchestrator (IPython shell, HPP env)
  └─> publishes MpcInput on /mpc_input
        └─> agimus_controller (Whole Body MPC)
              └─> linear_feedback_controller (LFC)
                    └─> joint torque commands → robot / Gazebo
```

**Active DOFs:** right arm only (7)

The left arm, torso, wheels, grippers, head and mobile base are locked via
`LockedJoint` constraints in the HPP model (`anchor` root joint).

### Planning pipeline

```
q_init → [p1: approach] → qpg → [p2: insertion] → qg
  ↑                                                  ↓
  └──────── [p4: retreat] ← qpg ← [p3: retraction] ─┘
```

- **p1** (approach): right arm moves to pre-grasp pose in front of the hole
- **p2** (insertion): arm inserts along handle Z (world +Y, into the hole)
- **p3** (retraction): reverse of p2 (qg → qpg)
- **p4** (retreat): reverse of p1 (qpg → q_init)

### Key files

| File | Role |
|---|---|
| `launch/bringup.launch.py` | Main launch file |
| `config/agimus_controller_params.yaml` | MPC node parameters |
| `config/hpp_orchestrator_params.yaml` | Handle, tuck poses, MPC weights |
| `config/pylone_pose.yaml` | Pylone pose in base_link frame (editable per setup) |
| `hpp/orchestrator.py` | HPP planning + MPC publishing class |
| `hpp/orchestrator_node.py` | Interactive IPython entry point |
| `scripts/localize_pylone.py` | Pylone pose estimation from manual pointing |

---

## Dependencies

This demo requires source built of dependencies found in:
- [control.repos](../control.repos)

---

## Simulation

> [!NOTE]
> Gazebo simulation of TIAGo Pro requires high CPU frequency. Older machines may
> experience high load or timing errors.

### Step 1 — Launch Gazebo + MPC controller

```bash
ros2 launch agimus_demo_07_fixed_tiago_pro_deburring bringup.launch.py \
    use_gazebo:=true
```

This starts Gazebo with TIAGo Pro, the pylone, the LFC + JSE controllers,
and the agimus_controller waiting for a trajectory.

Optional arguments:

| Argument | Default | Description |
|---|---|---|
| `use_rviz` | `false` | Open RViz |
| `use_plotjuggler` | `false` | Open PlotJuggler with `plotjuggler/plotjuggler_view.xml` (measured vs target force; needs `use_force_feedback:=true` for `/sensor_with_force`) |
| `use_mpc_debugger` | `false` | Launch MPC debugger |

### Step 2 — Launch the HPP orchestrator

In a separate terminal:

```bash
python3 src/agimus-demos/agimus_demo_07_fixed_tiago_pro_deburring/hpp/orchestrator_node.py
```

### Step 3 — Plan and execute (in the IPython shell)

```python
o.sync_from_robot()      # sync right arm position from Gazebo
o.activate_lfc()         # switch arm to torque control + tool to its spindle velocity controller
o.plan()                 # run HPP planner

# Execute full sequence or step by step
o.execute()              # approach + insertion + retraction
o.execute([o.p1])        # approach only
o.execute([o.p1, o.p2]) # approach + insertion

# Check tracking error after execution
o.compare_pose(o.p1)     # position/rotation error vs end of p1
o.compare_pose()         # vs qg (insertion goal)

# Or plan and execute at once (after activate_lfc)
o.plan_and_execute()

# Spindle (config/hpp_orchestrator_params.yaml `spindle:`): execute() spins it
# at spindle.speed during the metal deburring stage only. Manual control:
o.set_spindle_speed(2.0) # or () for spindle.speed from the yaml
o.spindle_off()

# Visualise in Viser
o.init_viewer()
o.play(o.p1)
o.play(o.p2)
o.play(o.p3)
```

---

## Scene geometry

Pylone position is defined in `config/pylone_pose.yaml` and can be edited directly
or overwritten by `scripts/localize_pylone.py` on the real robot.

```
Pylone base (default):  x=1.5, y=0.0, z=1.03 m (base_link frame)
Active hole:            pylone/hole_right_25 — right face, y=-0.213, x=0.0, z=0.0 (pylone frame)
```

---

## Collision model visualisation

Simplified capsule geometries (`_sc` links) have been added to the Tiago Pro
right arm in `pal_sea_arm_description/urdf/arm/arm.urdf.xacro` for future MPC
collision avoidance (following the Panda `with_sc` pattern):

| Link | Radius | Length | Offset |
|---|---|---|---|
| `arm_right_3_link_sc` | 55 mm | 420 mm | origin |
| `arm_right_5_link_sc` | 55 mm | 420 mm | origin |
| `arm_right_7_link_sc` | 40 mm | 300 mm | +20 mm Z |

The capsules are only added when the xacro argument `with_sc:=true` is passed
(default is `false`, so normal bringup is unaffected).

To visualise them overlaid on the real geometry:

```bash
python3 scripts/display_collision_model.py
```

- **Without ROS**: loads via xacro directly, displays a static pose.
- **With ROS**: subscribes to `/robot_description` (injects `_sc` links into
  the calibrated URDF automatically) and `/joint_states` (live pose at 20 Hz).

---

## Real robot

See [README_real_robot.md](README_real_robot.md).
