"""Base class of the HMI servers, which answer queries."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Callable

from hmi_interfaces.action import Query

from .common import HMIResult, result_to_ros, trim_string
from .simple_action_server import SimpleActionServer

if TYPE_CHECKING:
    from rclpy.action.server import ServerGoalHandle
    from rclpy.node import Node


class AbstractHMIServer(ABC):
    """Abstract base class of the HMI servers.

    A subclass implements _determine_answer. The server executes one query at a time; a new query preempts the current
    one. Run the node in a MultiThreadedExecutor, so cancel requests are handled while a query is answered.
    """

    def __init__(self, node: Node, name: str) -> None:
        """Create the Query action server.

        Args:
            node: The node of the action server
            name: The name of the action, e.g. node.get_fully_qualified_name()
        """
        self._node = node
        self._server = SimpleActionServer(node, Query, name, self._execute_cb)
        self._node.get_logger().info(f'HMI server started on "{name}"')

    def destroy(self) -> None:
        """Destroy the action server."""
        self._server.destroy()

    def _execute_cb(self, goal_handle: ServerGoalHandle) -> Query.Result | None:
        goal: Query.Goal = goal_handle.request
        logger = self._node.get_logger()
        logger.info(f"I got a question: {goal.description}")
        logger.info(f"This is the grammar: {trim_string(goal.grammar)}, {goal.target}")

        def is_preempt_requested() -> bool:
            return self._server.is_preempt_requested(goal_handle) or not self._node.context.ok()

        result = self._determine_answer(
            description=goal.description,
            grammar=goal.grammar,
            target=goal.target,
            is_preempt_requested=is_preempt_requested,
        )
        if not result:
            logger.info("Cancelled by user")
            return None

        logger.info(f"result: {result}")
        return result_to_ros(result)

    def _publish_feedback(self) -> None:
        """Publish feedback for the current query, e.g. to tell the client that the user is still answering."""
        goal_handle = self._server.current_goal
        if goal_handle is not None and goal_handle.is_active:
            goal_handle.publish_feedback(Query.Feedback())

    @abstractmethod
    def _determine_answer(
        self, description: str, grammar: str, target: str, is_preempt_requested: Callable[[], bool]
    ) -> HMIResult | None:
        """Determine the answer to a query, blocking until it is known.

        Args:
            description: The question, for visualization
            grammar: The grammar of the answer, see grammar_parser
            target: The rule of the grammar to answer with
            is_preempt_requested: Returns True when the query is cancelled or preempted; return None as soon as
                possible then

        Returns:
            The answer, or None if nothing is heard. Raise an exception if an error occurred.
        """
