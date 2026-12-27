#!/bin/bash
# Run demo 02, 03 or 08 in headless Gazebo and record it.
#   run_motion.sh NAME PACKAGE REAL_TIME_FACTOR SIMULATED_SECONDS
source "$(dirname "$0")/env.sh"
name=$1 package=$2 factor=$3 seconds=$4
source "$DEMO/joint_model.sh"
python3 "$DEMO/make_world.py" "$OUT/$name.sdf" "$factor"
start "$name.recorder" python3 "$DEMO/recorder.py" "$OUT/$name.npz"
start "$name.launch" ros2 launch "$package" bringup.launch.py use_gazebo:=true \
    gz_headless:=true use_rviz:=false gz_world_path:="$OUT/$name.sdf"
python3 "$DEMO/sim_wait.py" "$seconds" "$(python3 -c "print($seconds / $factor * 3 + 120)")"
