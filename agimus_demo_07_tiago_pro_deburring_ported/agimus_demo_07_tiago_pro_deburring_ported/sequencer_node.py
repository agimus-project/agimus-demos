import argparse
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
from control_msgs.action import FollowJointTrajectory  # noqa: E402
from controller_manager_msgs.srv import ListControllers, SwitchController  # noqa: E402
from rcl_interfaces.srv import GetParameters, SetParametersAtomically  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.client import Client  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402
from tqdm import tqdm  # noqa: E402
from trajectory_msgs.msg import JointTrajectoryPoint  # noqa: E402

PLANNER_NODE = "/deburring_path_planner_node"
TUCK_HANDLE = "tuck"

# Order of values is: (force weights, handle name)
WEIGHTED_HANDLES = [
    ([0.0001, 0.0001, 0.0001], "hole_right_25"),
    ([0.0001, 0.0001, 0.0001], "hole_right_24"),
]

ARM_CONTROLLER = "arm_right_controller"
LFC_CONTROLLERS = ["linear_feedback_controller", "joint_state_estimator"]
# The tool joint is not part of the LFC, it is held by a position controller.
TOOL_JOINT = "arm_right_7_joint"
TOOL_JOINT_CONTROLLER = "arm_right_7_joint_position_controller"
TOOL_JOINT_MAX_VELOCITY = 0.3  # [rad/s]
# Simulation only: effort passthroughs of the arm joints. The ones of joints
# 1-6 are chained after the LFC and must be activated in the same switch.
TOOL_JOINT_PASSTHROUGH = "arm_right_7_joint_inertia_shaping_controller"
LFC_PASSTHROUGHS = [f"arm_right_{i}_joint_inertia_shaping_controller" for i in range(1, 7)]
SPINDLE_CONTROLLER = "gripper_right_forward_controller_vel"
SPINDLE_EFFORT_CONTROLLER = "gripper_right_controller_effort"


class SequencerNode(Node):
    def __init__(self):
        super().__init__("sequencer_node")

        # Actions

        self._deburring_action_client = ActionClient(
            self, DeburringPlanner, f"{PLANNER_NODE}/plan_deburring"
        )
        self._tool_joint_action_client = ActionClient(
            self,
            FollowJointTrajectory,
            f"/{TOOL_JOINT_CONTROLLER}/follow_joint_trajectory",
        )

        # Service clients

        self._set_param_cli = self.create_client(
            SetParametersAtomically, f"{PLANNER_NODE}/set_parameters_atomically"
        )
        self._get_param_cli = self.create_client(
            GetParameters, f"{PLANNER_NODE}/get_parameters"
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
        self._tool_joint_position: float | None = None
        self.create_subscription(JointState, "/joint_states", self._joint_state_cb, 10)

        self._progress_bar: tqdm | None = None
        self._last_handle_name: str | None = None
        self._is_planning = False
        self._last_progress = 0.0
        self._active_goal = None

        self.get_logger().info("Node started.")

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

    def _joint_state_cb(self, msg: JointState) -> None:
        if TOOL_JOINT in msg.name:
            self._tool_joint_position = msg.position[msg.name.index(TOOL_JOINT)]

    def set_weights_value(self, value: list[float]) -> None:
        """Sets parameter `weights.deburring_motion.w_desired_force` of the
        planner.

        Args:
            value (list[float]): 3 element list containing weights to be set for deburring force.

        Raises:
            RuntimeError: Service server is not reachable or rejected the value.
        """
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

    def switch_controllers(self, activate: list[str], deactivate: list[str]) -> None:
        """Strict switch of the controllers which are not already in the
        requested state."""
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

    def _controller_states(self) -> dict[str, str]:
        result = self._call_service_client(
            self._list_controllers_cli, ListControllers.Request()
        )
        return {c.name: c.state for c in result.controller}

    def _locked_tool_joint_value(self) -> float:
        """Value of the tool joint in the planner and MPC models."""
        request = GetParameters.Request(names=["locked_joints.names", "locked_joints.values"])
        result = self._call_service_client(self._get_param_cli, request)
        names = list(result.values[0].string_array_value)
        values = list(result.values[1].double_array_value)
        if TOOL_JOINT not in names:
            raise RuntimeError(f"'{TOOL_JOINT}' is not in the planner `locked_joints`.")
        return values[names.index(TOOL_JOINT)]

    def move_tool_joint_to_locked_value(self) -> None:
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
                time_from_start=Duration(seconds=duration).to_msg(),
            )
        ]
        future = self._tool_joint_action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        goal_handle = future.result() if future.done() else None
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"{TOOL_JOINT_CONTROLLER} rejected the goal.")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=duration + 5.0)
        if (
            not result_future.done()
            or result_future.result().status != GoalStatus.STATUS_SUCCEEDED
        ):
            raise RuntimeError(f"{TOOL_JOINT} did not reach its locked value.")

    def activate_controllers(self, require_spindle: bool = True) -> None:
        """Gives the arm to the LFC and the tool joint position controller, and
        switches the spindle to velocity control.

        Args:
            require_spindle (bool): Raise if the spindle controller cannot be
                activated.
        """
        # arm_right_controller and the tool joint controllers claim the same
        # joint, so this has to be a single switch.
        passthroughs = [c for c in LFC_PASSTHROUGHS if c in self._controller_states()]
        self.switch_controllers(
            passthroughs + LFC_CONTROLLERS + [TOOL_JOINT_CONTROLLER],
            [ARM_CONTROLLER, TOOL_JOINT_PASSTHROUGH],
        )
        self.move_tool_joint_to_locked_value()
        try:
            self.switch_controllers([SPINDLE_CONTROLLER], [SPINDLE_EFFORT_CONTROLLER])
        except RuntimeError as err:
            if require_spindle:
                raise RuntimeError(f"Spindle controller not activated: {err}") from err
            self.get_logger().warn(f"Spindle controller not activated (--no-spindle): {err}")

    def stop_spindle(self) -> None:
        self._spindle_pub.publish(Float64MultiArray(data=[0.0]))
        try:
            self.switch_controllers([SPINDLE_EFFORT_CONTROLLER], [SPINDLE_CONTROLLER])
        except RuntimeError as err:
            self.get_logger().warn(f"Failed to switch spindle back to effort: {err}")

    def teardown(self) -> None:
        """Stops the motion and the spindle, and gives the arm back to its
        position controller. Keeps going on errors, the arm has to be released."""
        try:
            self.cancel_active_goal()
        except Exception as err:
            print(f"Failed to cancel the goal: {err}")
        try:
            self.stop_spindle()
        except Exception as err:
            print(f"Failed to stop the spindle: {err}")
        # The LFC passthroughs claim the arm effort interfaces too, release
        # them in the same switch.
        try:
            self.switch_controllers(
                [ARM_CONTROLLER],
                LFC_CONTROLLERS + [TOOL_JOINT_CONTROLLER] + LFC_PASSTHROUGHS,
            )
        except Exception as err:
            print(
                f"FAILED to give the arm back to {ARM_CONTROLLER}: {err}\n"
                "Check `ros2 control list_controllers` before moving the robot."
            )

    def _close_progress_bar(self) -> None:
        if self._progress_bar is not None:
            self._progress_bar.close()
            self._progress_bar = None

    def _send_goal(
        self, handle: str, do_plan: bool, do_insertion: bool
    ) -> tuple[Any, Any]:
        goal_msg = DeburringPlanner.Goal(
            handle_name=handle,
            do_plan=do_plan,
            do_insertion=do_insertion,
        )
        if not self._deburring_action_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Planner action is not available!")

        self._is_planning = True
        self._last_handle_name = handle
        self._last_progress = 0.0
        self._close_progress_bar()
        self._progress_bar = tqdm(
            total=1,
            desc=f"Planning to: {self._last_handle_name}",
            unit="%",
            leave=False,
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
            error_msg = action_result.result.error_msg
            if error_msg != "":
                msg += f" Error message: '{error_msg}'."
            raise RuntimeError(msg)

    def cancel_active_goal(self) -> None:
        if self._active_goal is None:
            return
        self.get_logger().info("Canceling the running goal...")
        future = self._active_goal.cancel_goal_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        self._active_goal = None
        self._close_progress_bar()

    def plan_to_handle_with_confirmation(
        self, handle: str, do_insertion: bool = True
    ) -> None:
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
                    self.get_logger().info(
                        f"Execution declined for '{handle}'. Replanning..."
                    )
                    continue

                self.set_execution_paused(False)
                self._wait_for_result(result_future, {GoalStatus.STATUS_SUCCEEDED})
                return

            raise RuntimeError("Interrupted while waiting for replanning loop.")
        except BaseException:
            # Cancel while execution is still paused, so the previewed
            # trajectory never reaches the MPC.
            self.cancel_active_goal()
            raise

    def _feedback_callback(self, feedback_msg: DeburringPlanner.Feedback) -> None:
        """Prints ongoing statistics about action. Prints planning status
            as well as later motion execution status.

        Args:
            feedback_msg (DeburringPlanner.Feedback): Received action feedback.
        """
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
            delta = int((feedback - self._last_progress) * 100)
            self._progress_bar.update(delta)
            self._last_progress = feedback
        else:
            self._progress_bar.update(int(currently_planning))

        self._is_planning = currently_planning


def check_for_yes(prompt) -> bool:
    """Asks until the answer is 'y' or 'n'. EOF answers no."""
    while True:
        try:
            answer = input(prompt + " [y/n]: ").strip().lower()
        except EOFError:
            print()
            return False
        if answer in ("y", "yes"):
            return True
        if answer in ("n", "no"):
            return False
        print("Please answer 'y' or 'n'.")


def main(args=None) -> int:
    parser = argparse.ArgumentParser(
        description="Sequences the holes of the TIAGo Pro deburring demo."
    )
    parser.add_argument(
        "--hole",
        action="append",
        default=None,
        help="Handle to deburr instead of the default list (can be repeated).",
    )
    parser.add_argument(
        "--force-weight",
        type=float,
        default=None,
        help="Override the deburring force weight (x, y, z) of every hole, "
        "e.g. 0 in simulation.",
    )
    parser.add_argument(
        "--no-spindle",
        action="store_true",
        help="Continue when the spindle velocity controller cannot be activated "
        "(simulation without spindle controllers). Never on the robot.",
    )
    cli_args, ros_args = parser.parse_known_args(sys.argv[1:] if args is None else args)

    weighted_handles = WEIGHTED_HANDLES
    if cli_args.hole:
        weighted_handles = [(WEIGHTED_HANDLES[0][0], h) for h in cli_args.hole]
    if cli_args.force_weight is not None:
        weighted_handles = [([cli_args.force_weight] * 3, h) for _, h in weighted_handles]

    # The teardown needs ROS after Ctrl+C, so rclpy must not shut down on SIGINT.
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    sequencer_node = SequencerNode()
    controllers_switched = False
    try:
        if not check_for_yes(
            "Activate the LFC, the tool joint position controller and the spindle controller?"
        ):
            print("Controllers not activated, exiting.")
            return 0
        # Set before the switch: a failure halfway still has to be torn down.
        controllers_switched = True
        sequencer_node.activate_controllers(require_spindle=not cli_args.no_spindle)

        for weight, handle_name in weighted_handles:
            prompt = f"Next handle is '{handle_name}'. Do you want to plan this hole?"
            if not check_for_yes(prompt):
                continue
            try:
                sequencer_node.set_weights_value(weight)
                sequencer_node.plan_to_handle_with_confirmation(
                    handle_name, do_insertion=True
                )
            except RuntimeError as err:
                print(f"Error. {str(err)}. Skipping the handle!")

        if check_for_yes("Sequencing done. Do you want to tuck the arm?"):
            try:
                sequencer_node.plan_to_handle_with_confirmation(
                    TUCK_HANDLE, do_insertion=False
                )
            except RuntimeError as err:
                print(f"Error. {str(err)}. Arm not tucked!")
        print("Sequencing done, stopping the node")
    except KeyboardInterrupt:
        print("\nInterrupted.")
    except RuntimeError as err:
        print(f"Error: {err}. Stopping.")
        return 1
    finally:
        if controllers_switched:
            sequencer_node.teardown()
        sequencer_node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
