import argparse
import sys
from typing import Any

from agimus_demo_07_tiago_pro_deburring_ported.env_paths import (
    setup_extra_python_paths,
)

setup_extra_python_paths()

import rclpy  # noqa: E402
from action_msgs.msg import GoalStatus  # noqa: E402
from agimus_msgs.action import DeburringPlanner  # noqa: E402
from controller_manager_msgs.srv import ListControllers, SwitchController  # noqa: E402
from rcl_interfaces.srv import SetParametersAtomically  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.client import Client  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
from tqdm import tqdm  # noqa: E402

PLANNER_NODE = "/deburring_path_planner_node"
TUCK_HANDLE = "tuck"

# Order of values is: (force weights, handle name)
WEIGHTED_HANDLES = [
    ([0.0001, 0.0001, 0.0001], "hole_right_25"),
]

ARM_CONTROLLER = "arm_right_controller"
LFC_CONTROLLERS = ["linear_feedback_controller", "joint_state_estimator"]
LFC_CONTROLLER = "linear_feedback_controller"
# The LFC commands the 7 arm joints, all optimized by the MPC.
# In simulation it is chained into effort passthroughs of the arm joints (named
# like PAL's arm_right_<i>_joint_inertia_shaping_controller), which must be
# activated in the same switch. On the real robot it commands the joints
# directly, and PAL's own inertia shaping controllers claim the same effort
# interfaces: they must NOT be activated. The downstream controllers are
# therefore read from the LFC's required command interfaces, not from names.
SPINDLE_CONTROLLER = "gripper_right_forward_controller_vel"
# Re-estimates the bias of the F/T sensor (force_sensor_filter, launched with
# use_force_feedback:=true). The tool must touch nothing during the call.
FT_CALIBRATION_SERVICE = "/force_sensor_filter/calibrate"
SPINDLE_EFFORT_CONTROLLER = "gripper_right_controller_effort"
# Velocity command of the spindle [rad/s] while an insertion goal (insertion,
# deburring, retraction) is executed. Same value as the fixed demo.
DEFAULT_SPINDLE_SPEED = 1.0


class SequencerNode(Node):
    def __init__(self):
        super().__init__("sequencer_node")

        # Actions

        self._deburring_action_client = ActionClient(
            self, DeburringPlanner, f"{PLANNER_NODE}/plan_deburring"
        )

        # Service clients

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
        self._ft_calibration_cli = self.create_client(Trigger, FT_CALIBRATION_SERVICE)

        self._spindle_pub = self.create_publisher(
            Float64MultiArray, f"/{SPINDLE_CONTROLLER}/commands", 10
        )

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

    def calibrate_ft_sensor(self) -> str:
        """Re-estimates the bias of the F/T sensor (force_sensor_filter).

        Returns:
            str: Message of the calibration service.

        Raises:
            RuntimeError: Service not reachable, or the calibration failed.
        """
        result = self._call_service_client(
            self._ft_calibration_cli, Trigger.Request(), timeout=10.0
        )
        if result is None or not result.success:
            error_msg = getattr(result, "message", "Unknown error")
            raise RuntimeError(f"F/T sensor calibration failed: {error_msg}")
        return result.message

    def calibrate_ft_sensor_with_confirmation(self, handle: str) -> bool:
        """Asks the operator to re-calibrate the F/T sensor before the
        insertion into `handle`, with the arm at the pre-insertion pose.

        The bias drifts (and shifts after an unexpected contact): a stale bias
        is seen by the MPC as a constant contact force.

        Returns:
            bool: Whether the insertion can go on (False: skip it).
        """
        prompt = (
            f"The arm is at the pre-insertion pose of '{handle}'. Re-calibrate "
            "the F/T sensor bias now? The tool must touch nothing and the arm "
            "must be still"
        )
        if not check_for_yes(prompt):
            self.get_logger().warn(
                f"Inserting into '{handle}' WITHOUT re-calibrating the F/T sensor."
            )
            return True
        while rclpy.ok():
            try:
                message = self.calibrate_ft_sensor()
                print(f"F/T sensor calibrated: {message}")
                return True
            except RuntimeError as err:
                print(f"Error. {err}")
            if not check_for_yes("Retry the calibration?"):
                return check_for_yes(
                    f"Insert into '{handle}' anyway, without re-calibration?"
                )
        raise RuntimeError("Interrupted while calibrating the F/T sensor.")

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
            raise RuntimeError(
                f"switch_controllers rejected (+{activate} -{deactivate})."
            )
        self.get_logger().info(f"Controllers switched (+{activate} -{deactivate}).")

    def _lfc_downstream_controllers(self) -> list[str]:
        """Controllers the LFC is chained into, i.e. the loaded controllers
        exporting a command interface the LFC requires (`<controller>/<iface>`).
        Empty when the LFC commands the hardware directly."""
        controllers = self._call_service_client(
            self._list_controllers_cli, ListControllers.Request()
        ).controller
        names = {c.name for c in controllers}
        lfc = next((c for c in controllers if c.name == LFC_CONTROLLER), None)
        if lfc is None:
            raise RuntimeError(f"{LFC_CONTROLLER} is not loaded.")
        downstream = []
        for interface in lfc.required_command_interfaces:
            prefix = interface.split("/", 1)[0]
            if prefix in names and prefix not in downstream:
                downstream.append(prefix)
        return downstream

    def _controller_states(self) -> dict[str, str]:
        result = self._call_service_client(
            self._list_controllers_cli, ListControllers.Request()
        )
        return {c.name: c.state for c in result.controller}

    def activate_controllers(self, require_spindle: bool = True) -> None:
        """Gives the arm to the LFC, and switches the spindle to velocity
        control.

        Args:
            require_spindle (bool): Raise if the spindle controller cannot be
                activated.
        """
        # arm_right_controller and the LFC claim the same joints, so this has
        # to be a single switch.
        passthroughs = self._lfc_downstream_controllers()
        self.switch_controllers(passthroughs + LFC_CONTROLLERS, [ARM_CONTROLLER])
        self.activate_spindle(require_spindle)

    def activate_spindle(self, require_spindle: bool = True) -> bool:
        """Switches the spindle from its effort controller to its velocity
        controller, and commands it to stand still.

        Args:
            require_spindle (bool): Raise if the spindle controller cannot be
                activated.

        Returns:
            bool: Whether the spindle velocity controller is active.
        """
        try:
            self.switch_controllers([SPINDLE_CONTROLLER], [SPINDLE_EFFORT_CONTROLLER])
        except RuntimeError as err:
            if require_spindle:
                raise RuntimeError(f"Spindle controller not activated: {err}") from err
            self.get_logger().warn(
                f"Spindle controller not activated (--no-spindle): {err}"
            )
            return False
        self.set_spindle_speed(0.0)
        return True

    def set_spindle_speed(self, speed: float) -> None:
        """Publishes a velocity command [rad/s] to the spindle (step, no ramp).
        0.0 stops it."""
        self._spindle_pub.publish(Float64MultiArray(data=[float(speed)]))
        self.get_logger().info(f"Spindle speed -> {float(speed):g} rad/s")

    def stop_spindle(self) -> None:
        self.set_spindle_speed(0.0)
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
        # The LFC passthroughs (simulation) claim the arm effort interfaces
        # too, release them in the same switch.
        try:
            self.switch_controllers(
                [ARM_CONTROLLER],
                LFC_CONTROLLERS + self._lfc_downstream_controllers(),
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
        self,
        handle: str,
        do_plan: bool,
        do_insertion: bool,
        ready_timeout_sec: float = 60.0,
        retry_period_sec: float = 1.0,
    ) -> tuple[Any, Any]:
        """Sends a goal to the planner.

        The planner rejects goals until it is initialized (it waits for the
        MPC to publish /mpc_buffer_size, the robot model, TFs...), which can
        take a while after the LFC is activated. A rejected goal is therefore
        sent again every `retry_period_sec`, for up to `ready_timeout_sec`.
        """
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

        clock = self.get_clock()
        deadline_ns = clock.now().nanoseconds + int(ready_timeout_sec * 1e9)
        while True:
            future = self._deburring_action_client.send_goal_async(
                goal_msg, feedback_callback=self._feedback_callback
            )
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            if not future.done():
                self._close_progress_bar()
                raise RuntimeError("Planner action does not respond!")

            goal_handle = future.result()
            if goal_handle.accepted:
                break
            if clock.now().nanoseconds >= deadline_ns:
                self._close_progress_bar()
                raise RuntimeError(
                    f"Action call was rejected (still rejected after "
                    f"{ready_timeout_sec:.0f} s)! Check the planner logs for the reason."
                )
            self.get_logger().warn(
                "Goal rejected, the planner is probably not initialized yet "
                "(see its 'Waiting for ...' logs). Retrying...",
                throttle_duration_sec=5.0,
            )
            retry_ns = clock.now().nanoseconds + int(retry_period_sec * 1e9)
            while rclpy.ok() and clock.now().nanoseconds < retry_ns:
                rclpy.spin_once(self, timeout_sec=0.1)
            if not rclpy.ok():
                self._close_progress_bar()
                raise RuntimeError("Interrupted while waiting for the planner.")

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
        self,
        handle: str,
        do_insertion: bool = True,
        do_plan: bool = True,
        spindle_speed: float = 0.0,
    ) -> None:
        """Plans, previews and (once confirmed) executes a goal.

        Args:
            handle (str): Handle to go to.
            do_insertion (bool): Insert into the handle (and deburr, retract).
            do_plan (bool): Plan the approach to the handle. False: the
                insertion starts from the current configuration (the arm is
                expected at the pre-insertion pose).
            spindle_speed (float): Spindle velocity [rad/s] while the
                confirmed trajectory is executed, stopped right after it
                (also on failure / interruption). 0.0: spindle not commanded.
        """
        self.set_execution_paused(True)
        try:
            while rclpy.ok():
                goal_handle, result_future = self._send_goal(
                    handle, do_plan=do_plan, do_insertion=do_insertion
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

                if spindle_speed != 0.0:
                    self.set_spindle_speed(spindle_speed)
                try:
                    self.set_execution_paused(False)
                    self._wait_for_result(result_future, {GoalStatus.STATUS_SUCCEEDED})
                finally:
                    if spindle_speed != 0.0:
                        self.set_spindle_speed(0.0)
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
        "--no-ft-calibration",
        action="store_true",
        help="Do not offer to re-calibrate the F/T sensor bias before each "
        "insertion (e.g. without force_sensor_filter).",
    )
    parser.add_argument(
        "--no-spindle",
        action="store_true",
        help="Continue when the spindle velocity controller cannot be activated "
        "(simulation without spindle controllers). Never on the robot.",
    )
    parser.add_argument(
        "--spindle-speed",
        type=float,
        default=DEFAULT_SPINDLE_SPEED,
        help="Spindle velocity [rad/s] while an insertion (insertion, deburring, "
        f"retraction) is executed (default: {DEFAULT_SPINDLE_SPEED:g}). 0 leaves "
        "the spindle alone (its controllers are not switched).",
    )
    cli_args, ros_args = parser.parse_known_args(sys.argv[1:] if args is None else args)

    weighted_handles = WEIGHTED_HANDLES
    if cli_args.hole:
        weighted_handles = [(WEIGHTED_HANDLES[0][0], h) for h in cli_args.hole]
    if cli_args.force_weight is not None:
        weighted_handles = [
            ([cli_args.force_weight] * 3, h) for _, h in weighted_handles
        ]

    # The teardown needs ROS after Ctrl+C, so rclpy must not shut down on SIGINT.
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    sequencer_node = SequencerNode()
    controllers_switched = False
    spindle_active = False
    try:
        # if not check_for_yes(
        #     "Activate the LFC, the tool joint position controller and the spindle controller?"
        # ):
        #     print("Controllers not activated, exiting.")
        #     return 0
        # # Set before the switch: a failure halfway still has to be torn down.
        # controllers_switched = True
        # sequencer_node.activate_controllers(require_spindle=not cli_args.no_spindle)

        # The spindle is handled independently of the LFC activation above.
        if cli_args.spindle_speed != 0.0:
            # Set before the switch: a failure halfway still has to be torn down.
            spindle_active = True
            spindle_active = sequencer_node.activate_spindle(
                require_spindle=not cli_args.no_spindle
            )
        spindle_speed = cli_args.spindle_speed if spindle_active else 0.0
        if spindle_active:
            print(f"Spindle runs at {spindle_speed:g} rad/s during the insertions.")
        else:
            print("Spindle not commanded.")

        for weight, handle_name in weighted_handles:
            prompt = f"Next handle is '{handle_name}'. Do you want to plan this hole?"
            if not check_for_yes(prompt):
                continue
            try:
                sequencer_node.set_weights_value(weight)
                if cli_args.no_ft_calibration:
                    sequencer_node.plan_to_handle_with_confirmation(
                        handle_name, do_insertion=True, spindle_speed=spindle_speed
                    )
                    continue
                # Approach first, then re-calibrate the F/T sensor at the
                # pre-insertion pose (no contact), then insert from there.
                sequencer_node.plan_to_handle_with_confirmation(
                    handle_name, do_insertion=False
                )
                if not sequencer_node.calibrate_ft_sensor_with_confirmation(
                    handle_name
                ):
                    print(f"Insertion into '{handle_name}' skipped.")
                    continue
                sequencer_node.plan_to_handle_with_confirmation(
                    handle_name,
                    do_insertion=True,
                    do_plan=False,
                    spindle_speed=spindle_speed,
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
        elif spindle_active:
            try:
                sequencer_node.cancel_active_goal()
            except Exception as err:
                print(f"Failed to cancel the goal: {err}")
            try:
                sequencer_node.stop_spindle()
            except Exception as err:
                print(f"Failed to stop the spindle: {err}")
        sequencer_node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
