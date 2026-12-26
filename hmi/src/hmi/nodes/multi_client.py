"""Forwards queries to all HMI servers in a namespace and answers with the first answer."""

from __future__ import annotations

import time
from typing import TYPE_CHECKING, Any, Callable

from action_msgs.msg import GoalStatus
from hmi_interfaces.action import Query
from rclpy.action import ActionClient, get_action_names_and_types
from rclpy.callback_groups import ReentrantCallbackGroup

from hmi.common import trim_string
from hmi.nodes import run_node
from hmi.simple_action_server import SimpleActionServer

if TYPE_CHECKING:
    from rclpy.action.client import ClientGoalHandle
    from rclpy.action.server import ServerGoalHandle
    from rclpy.node import Node
    from rclpy.task import Future

QUERY_TYPE = "hmi_interfaces/action/Query"


def goal_to_str(goal: Query.Goal) -> str:
    """Describe a goal for the log."""
    return f'description: "{goal.description}", grammar: "{trim_string(goal.grammar)}", target: "{goal.target}"'


def result_to_str(result: Query.Result) -> str:
    """Describe a result for the log."""
    return f'[Result: "{result.sentence}", Semantics: "{result.semantics}"]'


class HMIClient:
    """Sends one goal to one HMI server and tracks it."""

    def __init__(self, node: Node, name: str) -> None:
        """Create the action client.

        Args:
            node: The node of the action client
            name: The name of the Query action of the server
        """
        self.name = name
        self._node = node
        self._client = ActionClient(node, Query, name, callback_group=ReentrantCallbackGroup())
        self._goal_handle: ClientGoalHandle | None = None
        self._result_future: Future | None = None
        self._rejected = False
        self._canceled = False

    def __str__(self) -> str:
        return f"HMIClient(name={self.name!r})"

    def __repr__(self) -> str:
        return f"HMIClient(name={self.name!r}, done={self.done}, succeeded={self.succeeded})"

    def send_goal(self, goal: Query.Goal, feedback_callback: Callable[[Any], None]) -> None:
        """Send the goal to the server, waiting at most 0.1 s for the server."""
        self._node.get_logger().info(f"sending {self.name} the following goal: {goal_to_str(goal)}")
        self._client.wait_for_server(timeout_sec=0.1)
        goal_future = self._client.send_goal_async(goal, feedback_callback=feedback_callback)
        goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future: Future) -> None:
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self._rejected = True
            return
        self._goal_handle = goal_handle
        self._result_future = goal_handle.get_result_async()
        if self._canceled:
            # Canceled before the goal was accepted
            goal_handle.cancel_goal_async()

    @property
    def done(self) -> bool:
        """Whether the goal is finished, or rejected."""
        return self._rejected or (self._result_future is not None and self._result_future.done())

    @property
    def succeeded(self) -> bool:
        """Whether the goal succeeded."""
        response = self._response()
        return response is not None and response.status == GoalStatus.STATUS_SUCCEEDED

    def _response(self) -> Query.Impl.GetResultService.Response | None:
        if self._result_future is None or not self._result_future.done():
            return None
        return self._result_future.result()

    def get_result(self) -> Query.Result | None:
        """The result, if the goal succeeded."""
        response = self._response()
        if response is None or response.status != GoalStatus.STATUS_SUCCEEDED:
            return None
        return response.result

    def cancel_goal(self) -> None:
        """Cancel the goal, now or when it is accepted."""
        self._canceled = True
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()

    def destroy(self, timeout: float = 1.0) -> None:
        """Destroy the action client, after waiting at most timeout [s] for the result of a canceled goal.

        The server can't send the result when the client is gone already.
        """
        end = time.monotonic() + timeout
        while self._canceled and not self.done and time.monotonic() < end:
            time.sleep(0.01)
        self._client.destroy()


class MultiClient:
    """Query action server that forwards every goal to all Query servers in the server namespace.

    Servers that appear while a goal is executed get it as well. The first result is the result of the goal; the goals
    of the other servers are canceled.
    """

    def __init__(self, node: Node, name: str, server_namespace: str) -> None:
        """Create the action server.

        Args:
            node: The node of the action server
            name: The name of the Query action
            server_namespace: The namespace of the HMI servers to forward to
        """
        self._node = node
        self._action_name = name
        self._server_namespace = server_namespace.rstrip("/")
        self._server = SimpleActionServer(node, Query, name, self.execute_cb)
        node.get_logger().info(f"{name} started with ns: {server_namespace}")

    def destroy(self) -> None:
        """Destroy the action server."""
        self._server.destroy()

    def execute_cb(self, goal_handle: ServerGoalHandle) -> Query.Result | None:
        """Forward the goal to all HMI servers until one of them succeeds, or all of them failed."""
        logger = self._node.get_logger()
        goal: Query.Goal = goal_handle.request
        logger.info(f"got a goal: {goal_to_str(goal)}")

        def feedback_callback(feedback_msg: Query.Impl.FeedbackMessage) -> None:
            if goal_handle.is_active:
                goal_handle.publish_feedback(feedback_msg.feedback)

        clients: dict[str, HMIClient] = {}
        try:
            self._forward_until_done(goal_handle, clients, feedback_callback)
            result = self._take_result(clients)
        finally:
            for client in clients.values():
                client.destroy()

        if result is not None:
            logger.info(f"result: {result_to_str(result)}")
        else:
            logger.warning("no result received")

        if self._server.is_preempt_requested(goal_handle):
            return None
        return result

    def _forward_until_done(
        self, goal_handle: ServerGoalHandle, clients: dict[str, HMIClient], feedback_callback: Callable[[Any], None]
    ) -> None:
        """Send the goal to every new server, until one succeeded, all failed, or the goal is preempted."""
        logger = self._node.get_logger()
        while self._node.context.ok():
            # the goal could be cancelled or preempted
            if self._server.is_preempt_requested(goal_handle):
                logger.info(f"preempt requested ({self._action_name})")
                return

            # check if a new server registered
            new_server_names = set(self.find_servers()) - set(clients)
            if new_server_names:
                logger.info(f"{len(new_server_names)} new client(s) found: {new_server_names}")
                for server_name in sorted(new_server_names):
                    client = HMIClient(self._node, server_name)
                    client.send_goal(goal_handle.request, feedback_callback)
                    clients[server_name] = client

            # check if we are done
            if self.one_client_done(list(clients.values())):
                return

            logger.debug("spinning...")
            time.sleep(0.1)

    def _take_result(self, clients: dict[str, HMIClient]) -> Query.Result | None:
        """The first result of the clients, after canceling the goals of the clients that aren't done."""
        logger = self._node.get_logger()
        result = None
        for client in clients.values():
            result = client.get_result()
            if result is not None:
                logger.info(f"taking the result from: {client}")
                break

        # cancel all the others
        for client in clients.values():
            if not client.done:
                logger.info(f"cancel: {client}")
                client.cancel_goal()
        return result

    def one_client_done(self, clients: list[HMIClient]) -> bool:
        """Whether a client succeeded, or no client is active anymore."""
        active_clients = 0
        for client in clients:
            if client.done:
                # client is done, so we might have a result
                if client.succeeded:
                    # client has a good result, so we can quit now
                    self._node.get_logger().info(f"client has a result: {client!r}")
                    return True
            else:
                # client is still pending/active
                active_clients += 1

        if active_clients:
            return False
        self._node.get_logger().error(
            f"there are no active hmi clients at this moment, {len(clients)} of them did not succeed"
        )
        return True

    def _action_names_and_types(self) -> list[tuple[str, list[str]]]:
        # Rolling deprecates the rclpy.action function for the Node method, which Jazzy doesn't have
        if hasattr(self._node, "get_action_names_and_types"):
            names_and_types: list[tuple[str, list[str]]] = self._node.get_action_names_and_types()
            return names_and_types
        return get_action_names_and_types(self._node)

    def find_servers(self) -> list[str]:
        """The names of the Query action servers in the server namespace, except this one."""
        prefix = self._server_namespace + "/"
        return [
            name
            for name, types in self._action_names_and_types()
            if QUERY_TYPE in types and name.startswith(prefix) and name != self._action_name
        ]


def main() -> None:
    """Run the multi client, which forwards to the HMI servers in the hmi namespace below its own namespace."""

    def setup(node: Node) -> MultiClient:
        namespace = node.get_namespace().rstrip("/")
        return MultiClient(node, node.get_fully_qualified_name(), f"{namespace}/hmi")

    run_node("multi_client", setup)


if __name__ == "__main__":
    main()
