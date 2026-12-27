---
venue: ICRA
year: 2026
repo: agimus-project__agimus-demos
url: https://github.com/agimus-project/agimus-demos
commit: 5586a0e
paper: "Learning-Guided Force-Feedback Model Predictive Control with Obstacle Avoidance for Robotic Deburring"
languages: Python, C++
ros: ROS 2 Humble (Gazebo Fortress, ros2_control)
upstream_docker: "yes, development image gitlab.laas.fr:4567/agimus-project/agimus_dev_container (public)"
replication_files: Dockerfile, .dockerignore, docker/fetch_lfs.py, docker/patch_dependencies.py, docker/demo/env.sh, docker/demo/make_world.py, docker/demo/recorder.py, docker/demo/sim_wait.py, docker/demo/run_motion.sh, docker/demo/run_deburring.sh, docker/demo/run_demo.sh, docker/demo/evaluate.py, docker/demo/diffusion_check.py, docker/demo/cpu_torch/sitecustomize.py, docker/demo/joint_model.sh, docker/demo/joint_model.py, docker/demo/armature (optional joint model, added for this branch)
base_image: "gitlab.laas.fr:4567/agimus-project/agimus_dev_container@sha256:e9ce5b4b (tag humble-devel-control, built 2026-12-22)"
gpu_required: "no; the authors run the diffusion model on an RTX 3060, here on the CPU"
data: "Git LFS files of the repository (diffusion weights 18 MB, stored trajectories), fetched during the build"
demo: "Franka arm in headless Gazebo with the authors' launch files: demo 02 (PD+), 03 (MPC), 08 (collision avoidance), 07 (force-feedback MPC, authors' sequence of 7 holes, workpiece added to the world), and the released diffusion prior on the 7 holes"
run_command: "docker build -t osrr/agimus-project__agimus-demos:demo . && docker run --rm --cpus=3 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=38 osrr/agimus-project__agimus-demos:demo"
result: partial
result_detail: "Demos run in headless Gazebo, CPU, simulator waiting for the MPC; paper: real robot, 5 of 5 holes, force RMSE 7.98-17.41 N at 30 N. Own criterion met in 3 of 5 parts. Deburring sequence of 7 holes (25 N) not met: 2 of 7 holes pass in run 1, 0 of 7 in run 2; 1 of 4 executed with the diffusion prior in the loop. Pregrasp within 0.4 mm in 11 of 12 executed holes, force RMSE 8.3-29 N where the tool stayed within 5 mm of the axis and the arm did not snag; then slips, too much force or refused plans. Diffusion prior alone: 7 of 7 pregrasps (0.2 mm, no contact with the workpiece). Demo 03 RMSE 19.5 mm (limit 20), demo 08 9.9 mm to the obstacle (constraint 10) but -23.6 mm with full-length capsules, demo 02 fails (joint 7 amplitude -45 %)"
fixes: "trimesh pinned to 4.4.9; Callable import of agimus_pytroller; hpp.gepetto Python files of the pinned commit added; two upstream fixes of agimus_controller backported (f1e55ab, 11a5db4); LFS files downloaded in the build; workpiece added to the Gazebo world; error_on_no_data false so that the simulator waits for the MPC; .cuda() made a no-op for the CPU; own recorder and evaluator; no tracked file of the repository changed"
image_size: 16.4 GB (15.4 GB of it the authors' image)
build_minutes: "17 for the pull of the base image, then about 1 to 2"
work_minutes: 150
date: "2026-12-27"
---

# agimus-project/agimus-demos

## Summary

The code of the paper runs from planning to contact in simulation: HPP or the released diffusion model plans to a hole, the
force-feedback MPC inserts the tool, builds up the force and makes the circular motion. This needed five repairs in the
authors' current image, all outside this repository. Our criterion, fixed before the first scoring run, is met by demo 03, demo 08 and
the diffusion prior, and **not met** by demo 02 and by the main test, the authors' sequence of 7 holes: 2 of 7 holes pass in
the first run, 0 of 7 in the second. The paper reports 5 of 5 on the real robot. Approach and insertion are precise (0.4 mm in 11 of 12
executed holes); what fails is keeping the tool in the hole at the right force. This is a simulation with a workpiece that we
added, so it is not evidence against the results on the real robot.

## Repository

- ROS 2 packages with one demo each; demo 07 (`agimus_demo_07_deburring`) is the code of the paper: planner (HPP or diffusion),
  force-feedback MPC (Crocoddyl, mim_solvers, `force_feedback_mpc`), a sequencer with 7 holes in a plastic workpiece, the
  trained weights and stored trajectories. No evaluation script, no recorded data; the paper's holes are not named.
- Dependencies come from other AGIMUS repositories (`*.repos`) and are all built into the authors' public image.
- Read before starting: all issues and pull requests. #208 "Test model results in simulation" is still open, #235
  (diffusion and polishing) and #256 (TIAGo Pro) are not merged, #157 says that one of the lab's PCs is too slow for the
  500 Hz MPC; the paper used an i9-14900K.
- Metal workpiece and TIAGo Pro (demo 09 and others) were not run.

## Steps

1. The authors' image was pulled without an account and pinned by digest. It is newer than the `*.repos` pins (Pinocchio
   4.0.0 instead of 3.4.0, Crocoddyl 3.2.1 instead of 3.0.1). Build with 2 jobs, runs with `--cpus=3 --memory=24g`.
2. `import crocoddyl` failed: `'numpy._DTypeMeta' object is not subscriptable`, trimesh 5.2.5 with NumPy 1.21.5 -> trimesh 4.4.9.
3. The LFS files are pointers in a plain clone -> downloaded in the build, all 10 checksums match.
4. PyTorch 2.11.0 (CPU), pytorch-lightning 2.6.1 and diffusers 0.37.1, versions of the README of demo 07.
5. The authors' launch file publishes the workpiece only to the planner and the MPC; Gazebo has none, so the tool would push
   against nothing. `make_world.py` adds it as a fixed body. The visual mesh is used, because the collision mesh has no holes.
6. The criterion was written before the first scoring run (below).
7. Demo 07 needed four fixes, each found from a crash:
   - `ImportError: cannot import name 'Callable' from 'abc'` (agimus_pytroller 19f1a00, "ruff fixes") -> `collections.abc`.
   - `No module named 'hpp.gepetto'`: the image has hpp-gepetto-viewer 8, which renamed it -> Python files of the commit
     pinned in `planning.repos`.
   - `ResidualModelFrameRotationStatic requires exactly one end-effector pose`: agimus_controller at the pinned commit c62ed3b
     asserts one frame also in the residuals made for several, and demo 07 sends two -> assertions removed, as upstream
     did in f1e55ab (2026-08-20).
   - `mim_solvers::SolverCSQP::tryStep ... step_error` in the first solve: the constraint bounds are copied before
     Crocoddyl has filled them -> code of upstream commit 11a5db4 (2026-12-01).
8. The MPC cannot solve at 500 Hz in real time on 3 CPUs. The simulator therefore waits for every solution, with the
   documented option `error_on_no_data: false` of agimus_pytroller; the delay is always one cycle. The controller asks for 8 OpenMP threads, `OMP_THREAD_LIMIT=3`
   raised the real-time factor from 0.07 to 0.12-0.14.
9. Mistakes of ours in the evaluator, corrected without touching the criterion: start time of the reference in demo 02 (taken
   from the sag of joint 4); sign of the force (the recorded topic is the raw sensor, the authors' filter inverts it with
   `invert_forces: true`); the pregrasp was looked for in the previous retraction; the clearance of the diffusion paths first
   counted the authors' safety capsules, which reach 42 mm beyond the tool ball, as robot bodies.
   A first run of demo 07 was stopped after one hole (too slow, step 8) and a first recording of demo 03 had no robot
   description; neither was scored.

Criterion (all five parts, fixed beforehand; overall at most "partial", because the paper uses a real robot):

- C1 demo 02: every joint swings within 25 % of 0.1 rad, RMSE <= 0.04 rad.
- C2 demo 03: tool RMSE to the sinusoid <= 0.02 m, x and y peak to peak within 25 % of 0.10 m.
- C3 demo 08: hand to obstacle at least 8 mm (constraint 10 mm), both goals reached within 0.05 m.
- C4 demo 07, all 7 holes: a) pregrasp within 10 mm; during the constant-force phase b) tool within 3 mm of the hole axis and 5 mm in
  depth, c) mean normal force within 30 % of 25 N and RMSE <= 17.41 N (worst value of Table I), d) tilt 7.5 +- 2.5 deg and at least one
  turn, e) contact for 95 % of the time.
- C5 diffusion prior, all 7 holes: one of 10 samples accepted by the authors' own test (cost < 0.5), end within 10 mm and 5 deg, no
  penetration of the workpiece.

## Result

Deburring (demo 07, 25 N set point, 7.5 deg, one row per executed hole; force low-pass filtered at 10 Hz as in the paper). Failed parts of the
criterion in the last column.

| Run | Hole | Max. lateral [mm] | Mean force [N] | Force RMSE [N] | Contact [%] | Verdict |
|---|---|---|---|---|---|---|
| 1, HPP | left_41 | 2.3 | 22.1 | 9.13 | 98.9 | pass |
| | left_01 | 1.6 | 31.9 | 14.06 | 98.6 | pass |
| | left_04 | 61.1 | 29.5 | 5.59 | 100 | fail b (left the hole before contact, pressed beside it) |
| | back_left_4 | 5.6 | 62.5 | 74.55 | 99.0 | fail b, c (240 N for about 1 s) |
| | back_right_2 | 50.5 | 22.5 | 13.27 | 91.7 | fail b, d, e |
| | left_inside_33 | 313.6 | 0.5 | 24.46 | 0.1 | fail, pregrasp missed by 225 mm |
| | back_left_8 | - | - | - | - | not planned, "Invalid initial configuration!" |
| 2, HPP (final image, default command) | left_41 | 3.1 | 22.4 | 8.60 | 99.0 | fail b (limit 3.0) |
| | left_01 | 4.7 | 41.4 | 18.16 | 100 | fail b, c |
| | other five | - | - | - | - | not planned, "Invalid initial configuration!" |
| 3, diffusion in the loop, stopped after about 18 min | left_41 | 1.7 | 26.5 | 8.29 | 100 | pass |
| | left_01 | 1.4 | 48.5 | 29.01 | 100 | fail c |
| | left_04 | 1.5 | 43.6 | 20.99 | 100 | fail c |
| | back_left_4 | 5.1 | 34.1 | 16.94 | 100 | fail b, c |

| Quantity | Paper (real robot) | Ours (simulation) |
|---|---|---|
| Holes completed | 5 of 5 (Table I) | 2 of 7, 0 of 7; 1 of 4 executed with diffusion |
| Normal force RMSE | 11.30, 7.98, 17.20, 17.41, 15.34 N at 30 N (Table I) | 9.13 and 14.06 N (run 1, passed holes), 8.29 N (run 3, passed hole) at 25 N |
| MPC rate | 500 Hz in real time | 500 Hz in simulated time, 0.14 x real time |
| Diffusion | 25 denoising steps, RTX 3060 | 99 steps as in the released code, about 1 s per sample, CPU |

Set points, holes and robot differ, so the forces show the same order of magnitude and no more.

The other parts (two runs unless stated):

| Part | Result | Limit | Verdict |
|---|---|---|---|
| C1 demo 02, amplitude of joints 1-7 [rad] | 0.101, 0.099, 0.103, 0.100, 0.093, 0.076, 0.055 (same in both runs) | 0.075-0.125 | FAIL (joint 7) |
| C1, largest RMSE | 0.038 rad (joint 7) | 0.04 | met |
| C2 demo 03, tool RMSE (one scored run) | 19.5 mm, peak to peak 0.094 and 0.096 m in x and y | 20 mm, 0.075-0.125 m | PASS, just |
| C3 demo 08, hand to obstacle | 10.0 mm (run 1), 9.9 mm (run 2); below 10 mm for 0.1 % of the time | 8 mm | PASS |
| C3, closest to the two goals | 4.9 and 11.1 mm; 5.2 and 11.4 mm | 50 mm | met |
| C5 diffusion prior, 7 pregrasps | 7 of 7, end error 0.1-0.2 mm, smallest clearance 6.0 mm; 1 to 8 samples tried (seed 0) | 7 of 7 | PASS |

C2 allows one constant delay, which was fitted (0.92 s, filling of the reference buffer included); the text of the criterion
does not mention it. Without it the error would be larger.

```
[demo] stages:  pd FAIL  mpc PASS  collision PASS  deburring FAIL  diffusion PASS
[demo] RESULT: FAIL
```

What was observed in demo 07:

- For 2.0 s before every force ramp the position weight and the force reference are both zero
  (`w_frame_translation: [0, 0, 0]` in `deburring_motion`, 2 s of weight interpolation, then `force_ramp: 2.0`). In run 1 the tool drifts from 1 to 18 mm out of hole
  left_04 in that time without touching anything, and later presses 60 mm beside it. Does friction in the joints of the real
  robot hold it there? (Correction: the simulated joints have 0.2 N m of friction, from `franka_description`. See "Test of this branch".)
- Joint 7 swings at up to 2.6 rad/s from the insertion on (above 2 rad/s for 44 % of the time in run 2). The MPC assumes an
  armature of 0.1 for every joint (`pytroller_params.yaml`), which the simulated robot does not have. Is this the cause? Tested later, see "Test of this branch".
- "Invalid initial configuration!": in both runs the arm ended with the authors' safety capsules 8 to 9 mm inside the
  workpiece, joints within their limits. HPP is randomised and chose another arm posture in run 2, so the runs differ from
  the second hole on.
- After the first failed hole the later ones start from a bad posture; they are not independent trials.

Findings in the code:

| Where | Observation |
|---|---|
| agimus_controller c62ed3b, `robot_model.py:282` | `coal.Capsule(radius, halfLength)`: the second argument is the full length, so collision capsules are half as long as in the URDF. Demo 08 keeps 10 mm for these; with the URDF's length the capsules overlap by 23.6 mm (run 2). Corrected upstream in 1acd822 (2026-11-26), not in the pinned commit or the image |
| demo 07, `plastic_deburring_trajectory.py` | `circle_samples = omega / dt`: at 1 Hz one "circle" lasts 6.28 s and has 6.28 turns; 1 / (frequency dt) would give one turn. Recorded: 12.56 s for `n_circles: 2`. With `slope_circles: 1` no part has constant tilt, although the README says it is kept "for a moment" |
| demo 08, `goal_publisher.py:194` | the weight factor is `i / gain_schedule_points * dt` and ends at 0.01 instead of 1, so the weights jump at the end; demo 07 uses `i / gain_schedule_points` |
| demo 07, `diffusion_trajectory.py:45,70,71` | `.cuda()` is called whatever `device` says |
| demo 07, README lines 59 and 65 | the topic `/target_handle` is now an action, and `sequencer_node` needs the argument `plastic` or `metal` |

Demo 02, joint 7: is the smaller swing caused by the low gains of the wrist joints together with the velocity reference of
zero? Tested later, see "Test of this branch".

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/agimus-project__agimus-demos.git
cd agimus-project__agimus-demos
docker build -t osrr/agimus-project__agimus-demos:demo .
# all five parts, about 50 minutes here
docker run --rm --cpus=3 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=38 osrr/agimus-project__agimus-demos:demo
# one part (pd, mpc, collision, deburring, diffusion), recordings kept in <folder> (writable for uid 1000)
docker run --rm --cpus=3 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=38 -v <folder>:/out -e OUT=/out \
    osrr/agimus-project__agimus-demos:demo bash -c '$DEMO/run_demo.sh diffusion'
```

The default run ends with `RESULT: FAIL` and exit code 1, as here, because C1 and C4 are not met. The run with diffusion in the loop:
`bash -c 'export PYTHONPATH=$DEMO/cpu_torch:$PYTHONPATH; SEQUENCE_LIMIT=1100 $DEMO/run_deburring.sh diff 0.2 diffusion smooth_with_ocp:=true'`,
then `python3 $DEMO/evaluate.py deburring $OUT/diff.npz` after `source $DEMO/env.sh`.

## Limitations / notes

- Simulation only. The workpiece is our addition to the authors' world: rigid, fixed, visual mesh, Gazebo's default friction, no
  material removal. The obstacle of demo 08 is not a body in Gazebo; distances are computed from the recorded joints.
- Paper: 30 N, tilts of 7.5 and 15 deg, holes not named. Repository: 25 N, 7.5 deg, its own list of holes. No baseline was run.
- The simulator waits for the MPC, so nothing is said about meeting 500 Hz in real time. Real-time factors: 0.49 (demo 02), 0.19-0.20
  (03, 08), 0.14 (07). Other jobs on the computer, load 8 to 14.
- Demos 02, 03 and 08 are not locked to the simulator; they got more time through a slower world (0.5 and 0.2).
- Demo 07: three runs, no confidence interval. C2 was scored once, C5 twice with the same seed (not independent).
- The sign and pregrasp corrections of the evaluator were made after run 1 had been recorded; with the first version run 1
  had 0 of 7 holes. Run 2 was recorded and scored with the corrected version.
- The diffusion paths keep 6 mm or more between robot and workpiece, but the authors' safety capsules overlap it by 5 to 8 mm
  for four of the seven holes; the OCP treats them as a soft cost.
- Gazebo aborts when it is shut down ("Node needs to be associated with an executor"); this is after the recording.

## Reviewer note (2026-12-27)

- Demo 07 was scored again from the three recordings with separate code (own forward kinematics from the recorded URDF, a moving average instead of the filter):
  lateral error, depth, mean force, RMSE and contact of all 12 executed holes agree with the tables (largest difference 0.1 N, contact 0.2 points).
- The criterion file is dated 01:43, before the first scored run (02:16). The corrections of the evaluator came after run 1; its sign correction follows the
  authors' own `invert_forces: true`. They changed run 1 from 0 to 2 of 7 holes, and leaving out the safety capsules changed C5 from 3 to 7 of 7.
- Read in the source: `circle_samples = omega / dt`, the factor `i / gain_schedule_points * dt` in demo 08, the `.cuda()` calls, and the zero position weight
  in `deburring_motion`. The upstream commits 1acd822, f1e55ab and 11a5db4 exist and do what the log says.
- C1, C2, C3 and C5 were not computed again. The result is **partial**: the main test fails here, in a simulation that lacks properties of the real arm.

## Test of this branch (2026-12-27)

Extra runs on the same computer after the tables above. The criterion and the recorded results are unchanged. The expectations were written before the runs
(not all of them were right, see below). One run each, CPU only, 3 cores, on a computer with other jobs.

### Is the simulated robot the reason?

**Correction:** the simulated joints do have friction: 0.2 N m (Coulomb) and 0.003 N m s/rad (viscous) from `franka_description`. Only the motor inertia is missing,
because SDF has no such parameter.

- *Armature*: 0.1 kg m^2 for each joint, the value that the MPC assumes. `docker/demo/armature` is a small Gazebo plugin for this; it agrees with Pinocchio for a
  double pendulum with and without friction (difference below 0.001 rad in 1 s). A first version did not use the armature for friction and contact impulses,
  which gave a motionless joint 7 in demo 02; that run was discarded and the plugin corrected before any run of demo 07.
- *Friction*: 0.27, 0.44, 0.32, 0.64, 0.42, 0.15, 0.28 N m, half of the amplitudes that Gaz et al. (RA-L 2019) identified for a Panda arm, and a damping of
  1 N m s/rad as in the Panda model of MuJoCo Menagerie (not measured).
- All runs of demo 07 here use the authors' option `use_precomputed_trajectories:=true`, so the paths between the holes are always the same and all 7 holes are executed. Only the first path, to left_41, is planned anew by HPP.

Demo 07, C4 as above:

| Joint model | Passed | left_41 | left_01 | left_04 | back_left_4 | back_right_2 | left_inside_33 | back_left_8 |
|---|---|---|---|---|---|---|---|---|
| as released | 0 | 3.3 / 22.4 b | 4.2 / 32.8 bc | 63.2 / 29.2 b | 38.1 / 34.2 bc | 50.6 / 22.5 bd | abcde | 0.3 / 23.7 cde |
| armature | 0 | 3.2 / 22.6 b | 3.7 / 34.1 bc | 159.0 / 27.8 b | 18.4 / 35.8 bc | 47.9 / 22.7 b | abcde | 3.2 / 4.0 bce |
| friction and damping | 0 | 3.1 / 22.6 b | 0.7 / 34.4 c | 2.1 / 32.7 c | 5.8 / 34.9 bc | 33.2 / 24.5 b | abce | 2.7 / 10.1 ce |
| both | 1 | 2.3 / 22.9 pass | 3.9 / 34.2 bc | 4.3 / 32.1 b | 6.7 / 35.1 bc | 43.8 / 23.2 b | abcde | 3.1 / 16.0 bce |

Each cell: largest lateral error [mm] / mean force [N], and the parts of C4 that fail. The pregrasp is met within 0.6 mm in all holes except left_inside_33 (missed by 223 to 236 mm).

| Joint model | Joint 7 above 2 rad/s, after the first insertion | Lateral error at the start of the force ramp: left_04 | back_left_4 | back_right_2 [mm] |
|---|---|---|---|---|
| as released | 22.5 % | 20.8 | 8.7 | 31.2 |
| armature | 0.6 % | 17.4 | 8.5 | 27.9 |
| friction and damping | 0.5 % | 0.3 | 0.5 | 13.7 |
| both | 0.6 % | 0.3 | 0.5 | 10.3 |

- Both guesses of the log are right for what they were meant to explain: the fast swing of joint 7 goes away with the armature (and also with friction and damping),
  and friction with damping, but not the armature, keeps the tool in left_04 while the position weight goes to zero (4 s: 2 s of blending and 2 s at zero).
- **Neither makes the sequence pass.** A difference of one hole in one run each says nothing. What remains: too much force in left_01 and back_left_4 (33 to 36 N at 25 N), slipping in
  back_right_2, and left_inside_33, where the arm stops 22 to 24 cm before the pregrasp. The reason is not known. The rigid contact was not varied.
- With the stored trajectories the invalid start configurations of the runs above do not occur.

Demo 02, amplitude of joints 6 and 7 (reference 0.1 rad; P 10 and 5, D 2 and 1, velocity reference zero):

| Joint model | Joint 6 [rad] | Joint 7 [rad] | C1 |
|---|---|---|---|
| as released, repeated | 0.076 | 0.055 | FAIL |
| friction 0 | 0.090 | 0.088 | PASS |
| armature | 0.077 | 0.058 | FAIL |
| more friction and damping | 0.073 | 0.028 | FAIL |

So the friction of 0.2 N m explains most of the missing amplitude: joint 7 needs an error of 0.2 / 5 = 0.04 rad to move at all. The missing armature is not the
reason. (Expected without friction: 0.093 to 0.097 rad; it was 0.088.)

### Newer agimus_controller

Three later commits of `agimus_controller` matter here: 1acd822 (capsule length), 11a5db4 (constraint bounds) and f1e55ab (assertions). Newer versions were put before the
installed one, without the two repairs of `patch_dependencies.py`:

| Version | Demo 07 | Demo 08 |
|---|---|---|
| 4d2a325 (`main`, 2026-12-09; has the first two) | not run (the assertions are still there) | runs unchanged; C3 passes, 9.9 mm to the obstacle **with the full-length capsules** (18.0 and 12.5 mm to the goals) |
| f1e55ab (has all three) | stops in the first control step, `TypeError: 'Force' object is not subscriptable`; runs after one change (below) | the arm does not move: all points have `id=0`, and the controller now clears its buffer when the id does not increase. With increasing ids it stops with `Control.__init__() got an unexpected keyword argument 'next_states'`, so newer message packages are needed too |

- The change for demo 07 in `deburring_controller.py`, because the warm start reads the force by frame since f8bb683: `forces={self.mpc._ocp.frame_id: pin.Force(force)}`.
  With it the first three holes give the same picture as before (lateral error 3.4, 3.7 and 60.5 mm, mean force 22.1, 33.6 and 29.3 N; ended in the fourth hole by our time limit).
- So no single version repairs all three points without a change in the demos.

### Other checks

- Launch argument `precomputed_replay_speed_scale:=1.0` of demo 07: the planner still reports `x4.000`. The value in the YAML file has the name of the node and
  wins over the value of the launch file.
- `circle_samples = omega / dt`: `n_circles` is documented as "Number of circles to draw" and `frequency` as "Frequency at which circle is performed". No reading was
  found under which a circle of 6.28 s at 1 Hz is meant; the paper gives 5 s for a pass.
- The Docker files download from the authors' public registry, GitHub, PyPI and PyTorch. Nothing asks for an account or a licence agreement.

### Final test

Image built from a fresh clone of this branch, default command, without any optional setting:

- `pd FAIL  mpc PASS  collision PASS  deburring FAIL  diffusion PASS`, `RESULT: FAIL`, exit code 1, as in the runs above; about 27 minutes.
- Demo 02: joint 7 0.055 rad. Demo 03: 19.4 mm. Demo 08: 9.9 mm to the obstacle, 5.1 and 11.0 mm to the goals. Diffusion prior: 7 of 7.
- Demo 07: 1 of 7 holes. left_41 passes (2.2 mm, 22.1 N, RMSE 8.48 N), left_01 fails b and c (4.6 mm, 41.6 N), the other five are not planned ("Invalid initial configuration!").
- `docker/demo/armature/test_armature.py` passes in the image.
