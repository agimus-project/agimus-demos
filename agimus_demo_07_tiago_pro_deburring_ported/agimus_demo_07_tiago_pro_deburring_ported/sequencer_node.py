"""Sequencer of the TIAGo Pro deburring demo.

Port of agimus_demo_07_deburring/sequencer_node.py (Panda), without the
vision path. Sequence:

1. activate the LFC (arm_right_1..6_joint), the position controller of the
   locked tool joint (arm_right_7_joint, driven to its locked value) and the
   spindle velocity controller,
2. for every hole of `WEIGHTED_HANDLES`: set the deburring force weight, plan,
   preview in RViz / Viser, confirm, execute (approach, insertion, deburring,
   retraction),
3. ask whether to tuck the arm (goal with handle name `tuck`),
4. teardown, also on SIGINT: cancel the running goal, stop the spindle and
   switch it back to its effort controller, then
   `ros2 control switch_controllers --activate arm_right_controller
   --deactivate linear_feedback_controller joint_state_estimator
   arm_right_7_joint_position_controller`.

Rosbags are recorded separately with scripts/record_rosbag.sh.
"""

import argparse
import subprocess
import sys
import time
from typing import Any

from agimus_demo_07_tiago_pro_deburring_ported.env_paths import (
    setup_extra_python_paths,
)

setup_extra_python_paths()

import rclpy  # noqa: E402
from action_msgs.msg import GoalStatus  # noqa: E402
from agimus_msgs.action import DeburringPlanner  # noqa: E402
from builtin_interfaces.msg import Duration  # noqa: E402
from control_msgs.action import FollowJointTrajectory  # noqa: E402
from controller_manager_msgs.srv import ListControllers, SwitchController  # noqa: E402
from rcl_interfaces.srv import GetParameters, SetParametersAtomically  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from trajectory_msgs.msg import JointTrajectoryPoint  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.client import Client  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402
from tqdm import tqdm  # noqa: E402

PLANNER_NODE = "/deburring_path_planner_node"
TUCK_HANDLE = "tuck"

# Order of values is: (force weights, handle name). Will be extended to more
# holes; values of the TIAGo fixed demo.
WEIGHTED_HANDLES = [
    ([0.0001, 0.0001, 0.0001], "hole_right_25"),
]

LFC_CONTROLLERS = ["linear_feedback_controller", "joint_state_estimator"]
ARM_CONTROLLER = "arm_right_controller"
# The tool joint is not controlled by the LFC: it is held by its own position
# controller (config/arm_right_7_joint_position_controller.yaml).
TOOL_JOINT = "arm_right_7_joint"
TOOL_JOINT_CONTROLLER = "arm_right_7_joint_position_controller"
# Simulation only: effort passthrough of the tool joint, activated with the LFC
# by tiago_pro_common.launch.py, replaced by the position controller.
TOOL_JOINT_PASSTHROUGH = "arm_right_7_joint_inertia_shaping_controller"
TOOL_JOINT_MAX_VELOCITY = 0.3  # [rad/s] when driving the tool joint to its locked value
SPINDLE_CONTROLLER = "gripper_right_forward_controller_vel"
SPINDLE_EFFORT_CONTROLLER = "gripper_right_controller_effort"

def check_for_yes(prompt) -> bool:
    return input(prompt + " [Y/n]: ").lower() != "n"


class SequencerNode(Node):
    def __init__(self):
        super().__init__("sequencer_node")

        self._deburring_action_client = ActionClient(
            self, DeburringPlanner, f"{PLANNER_NODE}/plan_deburring"
        )
        self._set_param_cli = self.create_client(
            SetParametersAtomically, f"{PLANNER_NODE}/set_parameters_atomically"
        )
        self._set_execution_paused_cli = self.create_client(
            SetBool, f"{PLANNER_NODE}/set_execution_paused"
        )
        self._switch_controller_cli = self.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )
        self._list_controllers_cli = self.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self._spindle_pub = self.create_publisher(
            Float64MultiArray, f"/{SPINDLE_CONTROLLER}/commands", 10
        )
        self._get_param_cli = self.create_client(
            GetParameters, f"{PLANNER_NODE}/get_parameters"
        )
        self._tool_joint_action_client = ActionClient(
            self,
            FollowJointTrajectory,
            f"/{TOOL_JOINT_CONTROLLER}/follow_joint_trajectory",
        )
        self._tool_joint_position: float | None = None
        self.create_subscription(JointState, "/joint_states", self._joint_state_cb, 10)

        self._progress_bar: tqdm | None = None
        self._last_handle_name: str | None = None
        self._is_planning = False
        self._last_progress = 0.0
        self._active_goal = None

        self.get_logger().info("Node started.")

    # ── Services ─────────────────────────────────────────────────────────────

    def _call_service_client(
        self, service_client: Client, request: Any, timeout: float = 5.0
    ) -> Any:
        if not service_client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"Service {service_client.srv_name} is not reachable.")
        future = service_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"Service {service_client.srv_name} does not respond.")
        return future.result()

    def set_weights_value(self, value: list[float]) -> None:
        """Sets `weights.deburring_motion.w_desired_force` of the planner."""
        request = SetParametersAtomically.Request(
            parameters=[
                Parameter(
                    "weights.deburring_motion.w_desired_force",
                    Parameter.Type.DOUBLE_ARRAY,
                    value,
                ).to_parameter_msg()
            ]
        )
        result = self._call_service_client(self._set_param_cli, request)
        if not result.result.successful:
            raise RuntimeError(f"Failed to set force weights: {result.result.reason}")

    def set_execution_paused(self, paused: bool) -> None:
        result = self._call_service_client(
            self._set_execution_paused_cli, SetBool.Request(data=paused)
        )
        if result is None or not result.success:
            action = "pause" if paused else "resume"
            error_msg = getattr(result, "message", "Unknown error")
            raise RuntimeError(f"Failed to {action} trajectory execution: {error_msg}")

    # ── Controllers ──────────────────────────────────────────────────────────

    def _controller_states(self) -> dict[str, str]:
        result = self._call_service_client(
            self._list_controllers_cli, ListControllers.Request()
        )
        return {c.name: c.state for c in result.controller}

    def _switch(self, activate: list[str], deactivate: list[str]) -> None:
        """Strict switch, skipping controllers already in the requested state."""
        states = self._controller_states()
        activate = [c for c in activate if states.get(c) != "active"]
        deactivate = [c for c in deactivate if states.get(c) == "active"]
        if not activate and not deactivate:
            return
        request = SwitchController.Request(
            activate_controllers=activate,
            deactivate_controllers=deactivate,
            strictness=SwitchController.Request.STRICT,
            activate_asap=True,
        )
        request.timeout.sec = 5
        result = self._call_service_client(
            self._switch_controller_cli, request, timeout=10.0
        )
        if not result.ok:
            raise RuntimeError(f"switch_controllers rejected (+{activate} -{deactivate}).")
        self.get_logger().info(f"Controllers switched (+{activate} -{deactivate}).")

    def _joint_state_cb(self, msg: JointState) -> None:
        if TOOL_JOINT in msg.name:
            self._tool_joint_position = msg.position[msg.name.index(TOOL_JOINT)]

    def _locked_tool_joint_value(self) -> float:
        """Value of the tool joint in the planner / MPC models (planner
        parameter `locked_joints`)."""
        request = GetParameters.Request(names=["locked_joints.names", "locked_joints.values"])
        result = self._call_service_client(self._get_param_cli, request)
        names = list(result.values[0].string_array_value)
        values = list(result.values[1].double_array_value)
        if TOOL_JOINT not in names:
            raise RuntimeError(f"'{TOOL_JOINT}' is not in the planner `locked_joints`.")
        return values[names.index(TOOL_JOINT)]

    def move_tool_joint_to_locked_value(self) -> None:
        """Drive the tool joint to the value assumed by the planner and the MPC."""
        target = self._locked_tool_joint_value()
        deadline = time.monotonic() + 5.0
        while self._tool_joint_position is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self._tool_joint_position is None:
            raise RuntimeError(f"No '{TOOL_JOINT}' position on /joint_states.")
        duration = max(2.0, abs(target - self._tool_joint_position) / TOOL_JOINT_MAX_VELOCITY)
        self.get_logger().info(
            f"Moving {TOOL_JOINT} from {self._tool_joint_position:.3f} to its locked "
            f"value {target:.3f} rad in {duration:.1f} s."
        )
        if not self._tool_joint_action_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f"{TOOL_JOINT_CONTROLLER} action server is not available.")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [TOOL_JOINT]
        goal.trajectory.points = [
            JointTrajectoryPoint(
                positions=[target],
                velocities=[0.0],
                time_from_start=Duration(sec=int(duration), nanosec=int((duration % 1) * 1e9)),
            )
        ]
        future = self._tool_joint_action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        goal_handle = future.result() if future.done() else None
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"{TOOL_JOINT_CONTROLLER} rejected the goal.")
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=duration + 5.0)
        if not result_future.done() or result_future.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"{TOOL_JOINT} did not reach its locked value.")

    def activate_controllers(self) -> None:
        """Arm: arm_right_controller -> LFC + JSE (joints 1-6) and the tool joint
        position controller (joint 7, driven to its locked value).
        Spindle: effort -> velocity."""
        # Single strict switch: arm_right_controller and the tool joint
        # controllers claim the same joint. The passthrough only exists in
        # simulation (skipped when not active).
        self._switch(
            LFC_CONTROLLERS + [TOOL_JOINT_CONTROLLER],
            [ARM_CONTROLLER, TOOL_JOINT_PASSTHROUGH],
        )
        self.move_tool_joint_to_locked_value()
        try:
            self._switch([SPINDLE_CONTROLLER], [SPINDLE_EFFORT_CONTROLLER])
        except RuntimeError as err:
            self.get_logger().warn(f"Spindle controller not activated: {err}")

    def stop_spindle(self) -> None:
        self._spindle_pub.publish(Float64MultiArray(data=[0.0]))
        try:
            self._switch([SPINDLE_EFFORT_CONTROLLER], [SPINDLE_CONTROLLER])
        except RuntimeError as err:
            self.get_logger().warn(f"Failed to switch spindle back to effort: {err}")

    # ── Action ───────────────────────────────────────────────────────────────

    def _close_progress_bar(self) -> None:
        if self._progress_bar is not None:
            self._progress_bar.close()
            self._progress_bar = None

    def _send_goal(self, handle: str, do_plan: bool, do_insertion: bool) -> tuple[Any, Any]:
        goal_msg = DeburringPlanner.Goal(
            handle_name=handle, do_plan=do_plan, do_insertion=do_insertion
        )
        if not self._deburring_action_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(
                f"Action {self._deburring_action_client._action_name} is not available!"
            )
        self._is_planning = True
        self._last_handle_name = handle
        self._last_progress = 0.0
        self._close_progress_bar()
        self._progress_bar = tqdm(
            total=1, desc=f"Planning to: {handle}", unit="%", leave=False
        )
        future = self._deburring_action_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_callback
        )
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            raise RuntimeError("Planner action does not respond!")
        goal_handle = future.result()
        if not goal_handle.accepted:
            raise RuntimeError("Action call was rejected!")
        self._active_goal = goal_handle
        return goal_handle, goal_handle.get_result_async()

    def _wait_for_result(self, future: Any, accepted_statuses: set[int]) -> None:
        rclpy.spin_until_future_complete(self, future)
        self._close_progress_bar()
        self._active_goal = None
        action_result = future.result()
        if action_result.status not in accepted_statuses:
            msg = "Action failed!"
            if action_result.result.error_msg != "":
                msg += f" Error message: '{action_result.result.error_msg}'."
            raise RuntimeError(msg)

    def cancel_active_goal(self) -> None:
        if self._active_goal is None:
            return
        self.get_logger().info("Canceling the running goal...")
        future = self._active_goal.cancel_goal_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        self._active_goal = None
        self._close_progress_bar()

    def plan_to_handle_with_confirmation(self, handle: str, do_insertion: bool = True) -> None:
        """Plan with execution paused, preview, ask for confirmation, then
        execute or replan (Panda demo)."""
        self.set_execution_paused(True)
        try:
            while rclpy.ok():
                goal_handle, result_future = self._send_goal(
                    handle, do_plan=True, do_insertion=do_insertion
                )
                while rclpy.ok() and self._is_planning and not result_future.done():
                    rclpy.spin_once(self, timeout_sec=0.1)
                # If action already ended (e.g. planning failure), forward status.
                if result_future.done():
                    self._wait_for_result(result_future, {GoalStatus.STATUS_SUCCEEDED})
                    return
                prompt = (
                    f"Trajectory for '{handle}' is planned and shown in RViz / Viser. "
                    "Do you want to execute it? (answering 'n' will replan)"
                )
                if not check_for_yes(prompt):
                    cancel_future = goal_handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(self, cancel_future)
                    self._wait_for_result(
                        result_future,
                        {GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED},
                    )
                    self.get_logger().info(f"Execution declined for '{handle}'. Replanning...")
                    continue
                self.set_execution_paused(False)
                self._wait_for_result(result_future, {GoalStatus.STATUS_SUCCEEDED})
                return
            raise RuntimeError("Interrupted while waiting for replanning loop.")
        finally:
            try:
                self.set_execution_paused(False)
            except RuntimeError as err:
                self.get_logger().warn(
                    "Failed to resume trajectory execution after planning preview: " + str(err)
                )

    def _feedback_callback(self, feedback_msg: DeburringPlanner.Feedback) -> None:
        currently_planning = feedback_msg.feedback.planing
        if self._progress_bar is None:
            self._is_planning = currently_planning
            self._last_progress = feedback_msg.feedback.progress
            return
        if not currently_planning:
            if self._is_planning != currently_planning:
                self._progress_bar.close()
                self._progress_bar = tqdm(
                    total=100,
                    desc=f"Moving to handle: {self._last_handle_name}",
                    unit="%",
                    leave=False,
                )
            feedback = feedback_msg.feedback.progress
            self._progress_bar.update(int((feedback - self._last_progress) * 100))
            self._last_progress = feedback
        else:
            self._progress_bar.update(int(currently_planning))
        self._is_planning = currently_planning


def teardown(node: SequencerNode) -> None:
    """Stop motion, stop the spindle, give the arm back to its position controller."""
    try:
        node.cancel_active_goal()
    except Exception as err:  # keep going: the arm has to be released
        print(f"Failed to cancel the goal: {err}")
    try:
        node.stop_spindle()
    except Exception as err:
        print(f"Failed to stop the spindle: {err}")
    cmd = [
        "ros2",
        "control",
        "switch_controllers",
        "--activate",
        ARM_CONTROLLER,
        "--deactivate",
        *LFC_CONTROLLERS,
        TOOL_JOINT_CONTROLLER,
    ]
    print("Running: " + " ".join(cmd))
    subprocess.run(cmd, check=False)


def main(args=None) -> int:
    parser = argparse.ArgumentParser(
        description="Sequencer of the TIAGo Pro deburring demo (ported from Panda)."
    )
    parser.add_argument(
        "--hole",
        action="append",
        default=None,
        help="Handle to deburr instead of the default list (can be repeated).",
    )
    cli_args, ros_args = parser.parse_known_args(sys.argv[1:] if args is None else args)

    weighted_handles = WEIGHTED_HANDLES
    if cli_args.hole:
        default_weight = WEIGHTED_HANDLES[0][0]
        weighted_handles = [(default_weight, h) for h in cli_args.hole]

    # Do not let rclpy shut the context down on SIGINT: teardown still needs
    # ROS to cancel the goal and switch the controllers.
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = SequencerNode()
    lfc_activated = False
    try:
        if not check_for_yes(
            "Activate the LFC, the tool joint position controller and the spindle controller?"
        ):
            print("Controllers not activated, exiting.")
            return 0
        # Teardown as soon as a switch was attempted (e.g. the tool joint
        # failed to reach its locked value after the LFC was activated).
        lfc_activated = True
        node.activate_controllers()

        for weight, handle_name in weighted_handles:
            if not check_for_yes(f"Next handle is '{handle_name}'. Do you want to plan this hole?"):
                continue
            try:
                node.set_weights_value(weight)
                node.plan_to_handle_with_confirmation(handle_name, do_insertion=True)
            except RuntimeError as err:
                print(f"Error. {str(err)}. Skipping the handle!")

        if check_for_yes("Sequencing done. Do you want to tuck the arm?"):
            try:
                node.plan_to_handle_with_confirmation(TUCK_HANDLE, do_insertion=False)
            except RuntimeError as err:
                print(f"Error. {str(err)}. Arm not tucked!")
        print("Sequencing done, stopping the node")
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        if lfc_activated:
            teardown(node)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
