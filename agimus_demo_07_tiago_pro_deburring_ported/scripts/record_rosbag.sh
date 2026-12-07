#!/usr/bin/env bash
# Record a rosbag of the topics of interest for force tracking and MPC
# performance.
#
# Usage:
#   record_rosbag.sh [--light] [output_name] [extra ros2 bag record arguments...]
#
# Without output_name the bag is written to ./deburring_<date>_<time>.
# Stop the recording with Ctrl-C.
#
# --light: does not subscribe to the 1 kHz topics published by the robot
# (/sensor, /lfc_debug, F/T wrench, dynamic joint states). /sensor is published
# from the real time loop of the LFC, and each remote subscriber adds load on
# that loop. The measured state is still recorded at the MPC rate in /ocp_x0.
set -euo pipefail

LIGHT=false
if [[ "${1:-}" == "--light" ]]; then
  LIGHT=true
  shift
fi

OUTPUT="${1:-deburring_$(date +%Y%m%d_%H%M%S)}"
shift || true

# Published on the computer running the MPC, or at low rate by the robot.
TOPICS=(
  /mpc_input                                    # reference trajectory and force targets
  /mpc_buffer_size                              # MPC reference buffer (planner flow control)
  /ocp_x0                                       # measured state and force (contacts[0]) used by the MPC (MPC rate)
  /force_sensor_filter/wrench                   # gravity and bias compensated, filtered wrench (MPC force input)
  /force_sensor_filter/contact                  # contact flag of the force filter (informative)
  /control                                      # feedforward torque and Riccati gains
  /control_raw                                  # unfiltered MPC commands (input of control_filter)
  /ocp_solve_time                               # OCP solve time
  /mpc_debug                                    # KKT norm, solver iterations
  /gripper_right_forward_controller_vel/commands  # spindle speed
  /deburring_path_planner_node/target_pose      # last tool target sent to the MPC
  /joint_states                                 # all the joints of the robot
  /diagnostics                                  # low level (motor, safety, controller timing) diagnostics
  /diagnostics_agg
  /rosout                                       # logs of all the nodes, controller manager included
  /tf_static
)

# High rate topics.
if [[ "${LIGHT}" == false ]]; then
  TOPICS+=(
    /sensor                                     # raw robot state published by the LFC (1 kHz)
    /lfc_debug                                  # LFC internals (1 kHz)
    /ft_sensor_right_controller/wrench          # raw F/T sensor wrench
    /joint_torque_state_broadcaster/dynamic_joint_states  # robot: absolute_position, torques
    /dynamic_joint_states                       # simulation
    /tf
  )
fi

echo "Recording ${#TOPICS[@]} topics to '${OUTPUT}' (light: ${LIGHT}, Ctrl-C to stop)."
exec ros2 bag record -o "${OUTPUT}" "$@" "${TOPICS[@]}"
