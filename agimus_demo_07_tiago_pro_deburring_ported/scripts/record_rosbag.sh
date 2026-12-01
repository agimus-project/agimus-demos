#!/usr/bin/env bash
# Record a rosbag of the TIAGo Pro deburring demo (topics of interest for
# force tracking and MPC performance, as recorded by the fixed TIAGo demo).
#
# Usage:
#   record_rosbag.sh [output_name] [extra ros2 bag record arguments...]
#
# Without output_name the bag is written to ./deburring_<date>_<time>.
# Stop the recording with Ctrl-C.
set -euo pipefail

OUTPUT="${1:-deburring_$(date +%Y%m%d_%H%M%S)}"
shift || true

TOPICS=(
  /mpc_input                                    # reference trajectory and force targets
  /mpc_buffer_size                              # MPC reference buffer (planner flow control)
  /sensor                                       # raw robot state published by the LFC
  /sensor_with_force                            # robot state + filtered world aligned wrench, contact flag
  /ft_sensor_right_controller/wrench            # raw F/T sensor wrench
  /ocp_x0                                       # augmented x0 fed to the solver
  /control                                      # feedforward torque and Riccati gains
  /lfc_debug                                    # LFC internals
  /ocp_solve_time                               # OCP solve time
  /mpc_debug                                    # KKT norm, solver iterations
  /gripper_right_forward_controller_vel/commands  # spindle speed
  /deburring_path_planner_node/target_pose      # last tool target sent to the MPC
  /tf
  /tf_static
)

echo "Recording ${#TOPICS[@]} topics to '${OUTPUT}' (Ctrl-C to stop)."
exec ros2 bag record -o "${OUTPUT}" "$@" "${TOPICS[@]}"
