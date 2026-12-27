"""Action server that executes one goal at a time, where a new goal preempts the executing goal."""

from __future__ import annotations

import threading
from typing import TYPE_CHECKING, Any, Callable

from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup

if TYPE_CHECKING:
    from rclpy.action.server import ServerGoalHandle
    from rclpy.node import Node


class SimpleActionServer:
    """Action server with the goal policy of the ROS 1 actionlib SimpleActionServer.

    One goal is executed at a time. A new goal preempts the executing goal: the executing goal is aborted right away,
    and its execute_cb should return as soon as possible. The new goal is executed after that.

    execute_cb gets the goal handle and returns the result, or None if there is no result. The goal state is set from
    that: a result succeeds the goal, None cancels it when it got a cancel request and aborts it otherwise. An
    exception in execute_cb aborts the goal.

    Run the node in a MultiThreadedExecutor, so a cancel request or a new goal is handled while a goal is executed.
    """

    def __init__(
        self,
        node: Node,
        action_type: Any,  # noqa: ANN401
        action_name: str,
        execute_cb: Callable[[ServerGoalHandle], Any],
    ) -> None:
        """Create the action server.

        Args:
            node: The node of the action server
            action_type: The action type, e.g. hmi_interfaces.action.Query
            action_name: The name of the action
            execute_cb: Executes a goal, see the class documentation
        """
        self._node = node
        self._action_type = action_type
        self._execute_cb = execute_cb
        # Protects _goal and the state transitions of the goals
        self._lock = threading.Lock()
        # Only one execute_cb runs at a time
        self._execute_lock = threading.Lock()
        self._goal: ServerGoalHandle | None = None

        self._server = ActionServer(
            node,
            action_type,
            action_name,
            self._execute,
            handle_accepted_callback=self._handle_accepted,
            cancel_callback=self._cancel,
            callback_group=ReentrantCallbackGroup(),
        )

    def destroy(self) -> None:
        """Destroy the action server."""
        self._server.destroy()

    @property
    def current_goal(self) -> ServerGoalHandle | None:
        """The latest goal, if it isn't finished yet."""
        with self._lock:
            return self._goal

    @staticmethod
    def is_preempt_requested(goal_handle: ServerGoalHandle) -> bool:
        """Whether the goal got a cancel request, or was preempted by a new goal."""
        return goal_handle.is_cancel_requested or not goal_handle.is_active

    def _handle_accepted(self, goal_handle: ServerGoalHandle) -> None:
        with self._lock:
            previous = self._goal
            self._goal = goal_handle
            if previous is not None and previous.is_active:
                self._node.get_logger().info("Preempting the current goal for a new goal")
                previous.abort()
            goal_handle.execute()

    @staticmethod
    def _cancel(_goal_handle: ServerGoalHandle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle: ServerGoalHandle) -> Any:  # noqa: ANN401
        with self._execute_lock:
            result = None
            try:
                if not self.is_preempt_requested(goal_handle):
                    result = self._execute_cb(goal_handle)
            finally:
                # An exception is logged by the action server, which also aborts the goal and sends an empty result
                with self._lock:
                    if self._goal is goal_handle:
                        self._goal = None
                    if goal_handle.is_active:
                        if result is not None:
                            goal_handle.succeed()
                        elif goal_handle.is_cancel_requested:
                            goal_handle.canceled()
                        else:
                            goal_handle.abort()
        return result if result is not None else self._action_type.Result()
