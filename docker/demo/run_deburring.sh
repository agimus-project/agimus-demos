#!/bin/bash
# Run demo 07 (plastic workpiece) in headless Gazebo and record it.
#   run_deburring.sh NAME REAL_TIME_FACTOR hpp|diffusion [launch arguments]
# LOCKSTEP=1 (default) lets the simulator wait for the MPC, with the
# agimus_pytroller option error_on_no_data: false. With 0 a late solution stops
# the controller, as on the robot.
source "$(dirname "$0")/env.sh"
name=$1 factor=$2 generator=$3
shift 3
config=$(ros2 pkg prefix --share agimus_demo_07_deburring)/config/plastic/pytroller_params.yaml
if [ "${LOCKSTEP:-1}" = 1 ]; then
    sed -i 's/error_on_no_data: true/error_on_no_data: false/' "$config"
fi
grep error_on_no_data "$config"

wait_for() { # wait_for TEXT FILE SECONDS
    for _ in $(seq "$3"); do
        grep -q "$1" "$2" 2>/dev/null && return 0
        sleep 1
    done
    echo "[demo] no '$1' in $2 after $3 s"
    return 1
}

source "$DEMO/joint_model.sh"
python3 "$DEMO/make_world.py" "$OUT/$name.sdf" "$factor" workpiece
if [ "$generator" = hpp ]; then
    start "$name.hpp" ros2 launch agimus_demo_07_deburring visualization.launch.py \
        use_gepetto_gui:=false
    sleep 5
fi
start "$name.recorder" python3 "$DEMO/recorder.py" "$OUT/$name.npz"
start "$name.launch" ros2 launch agimus_demo_07_deburring bringup.launch.py \
    use_gazebo:=true gz_headless:=true use_rviz:=false \
    gz_world_path:="$OUT/$name.sdf" motion_generator:="$generator" "$@"
if wait_for "Node initialized\.\|Waiting for goal to be set" "$OUT/$name.launch.log" 300; then
    # Empty answers accept every question of the authors' sequencer.
    yes "" | timeout "${SEQUENCE_LIMIT:-5400}" ros2 run agimus_demo_07_deburring \
        sequencer_node plastic >"$OUT/$name.sequencer.log" 2>&1
    grep -aoE "Error\..*|Sequencing done.*" "$OUT/$name.sequencer.log"
fi
