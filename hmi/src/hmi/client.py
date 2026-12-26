"""Client to ask the user a question through the HMI."""

from __future__ import annotations

import threading
from typing import TYPE_CHECKING, Any

from action_msgs.msg import GoalStatus
from hmi_interfaces.action import Query
from rclpy.action import ActionClient

from .common import HMIResult, random_sentence, result_from_ros, verify_grammar

if TYPE_CHECKING:
    from rclpy.impl.rcutils_logger import RcutilsLogger
    from rclpy.node import Node
    from rclpy.task import Future

_STATUS_NAMES = {
    getattr(GoalStatus, name): name[len("STATUS_") :] for name in dir(GoalStatus) if name.startswith("STATUS_")
}


class HMITimeoutError(Exception):
    """The query didn't succeed: it timed out, or the server didn't answer it."""


def _truncate(data: str) -> str:
    return (data[:75] + "..") if len(data) > 75 else data  # noqa: PLR2004


def _print_example(logger: RcutilsLogger, sentence: str) -> None:
    logger.info(f"Example: \x1b[1;44m'{sentence}'\x1b[0m")


def _print_result(logger: RcutilsLogger, result: HMIResult) -> None:
    logger.info(f"Robot heard \x1b[1;42m'{result.sentence}'\x1b[0m {result.semantics}")


def _print_timeout(logger: RcutilsLogger) -> None:
    logger.info("Robot did not hear you \x1b[1;43m(timeout)\x1b[0m")


def _print_generic_failure(logger: RcutilsLogger) -> None:
    logger.error("Robot did not hear you \x1b[1;37;41m(speech failed)\x1b[0m")


def _wait_for_future(future: Future, timeout: float) -> bool:
    """Wait until the future is done, which needs an executor that spins the node in another thread."""
    if future.done():
        return True
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    return done.wait(timeout) or future.done()


class Client:
    """Ask the user questions through a Query action server.

    query blocks until the answer is known, while the node must be spun by an executor in another thread.
    """

    def __init__(self, node: Node, name: str | None = None, action_client: ActionClient | None = None) -> None:
        """Wrap the Query action interface with the API.

        Args:
            node: The node of the action client
            name: The name of the Query action, to create an action client for. Waits until the server is available.
            action_client: An existing Query action client, instead of name
        """
        self._logger = node.get_logger()
        if action_client is not None and name is None:
            self._client = action_client
        elif name is not None and action_client is None:
            self._client = ActionClient(node, Query, name)
            self._logger.info(f"Waiting for {name} server")
            self._client.wait_for_server()
            self._logger.info(f"Connected to {name}")
        else:
            msg = "name or action_client should be set, but not both"
            raise ValueError(msg)

        self._feedback = threading.Event()
        self.last_talker_id = ""

    def _feedback_callback(self, _feedback: Any) -> None:  # noqa: ANN401
        self._logger.info("Received feedback")
        self._feedback.set()

    def _wait_for_result_and_get(self, goal_future: Future, timeout: float) -> Query.Result:
        execute_timeout = timeout or 10.0
        preempt_timeout = 1.0

        if not _wait_for_future(goal_future, execute_timeout):
            _print_timeout(self._logger)
            msg = "Goal was not accepted within the time limit"
            raise HMITimeoutError(msg)
        goal_handle = goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            _print_generic_failure(self._logger)
            msg = "Goal was rejected"
            raise HMITimeoutError(msg)

        result_future = goal_handle.get_result_async()
        while not _wait_for_future(result_future, execute_timeout):
            if not self._feedback.is_set():
                # preempt action
                self._logger.debug("Canceling goal")
                goal_handle.cancel_goal_async()
                if _wait_for_future(result_future, preempt_timeout):
                    self._logger.info(f"Preempt finished within specified preempt_timeout [{preempt_timeout:.2f}]")
                else:
                    self._logger.warning(f"Preempt didn't finish specified preempt_timeout [{preempt_timeout:.2f}]")
                break
            self._feedback.clear()
            self._logger.info(f"I received feedback, let's wait another {execute_timeout:.2f} seconds")

        response = result_future.result() if result_future.done() else None
        if response is None or response.status == GoalStatus.STATUS_CANCELED:
            _print_timeout(self._logger)
            msg = "Goal did not succeed within the time limit"
            raise HMITimeoutError(msg)
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            _print_generic_failure(self._logger)
            msg = f"Goal did not succeed, it was: {_STATUS_NAMES.get(response.status, response.status)}"
            raise HMITimeoutError(msg)

        result: Query.Result = response.result
        return result

    def query(self, description: str, grammar: str, target: str, timeout: float = 10) -> HMIResult:
        """Perform a HMI query, returns a HMIResult.

        Args:
            description: The question, for visualization
            grammar: The grammar of the answer, see grammar_parser
            target: The rule of the grammar to answer with
            timeout: Time [s] to wait for the answer, extended for every feedback message during it; 0 means 10 s

        Raises:
            grammar_parser.cfgparser.GrammarError: The grammar is invalid
            HMITimeoutError: The query timed out or didn't succeed
        """
        self._logger.info(f"Question: {description}, grammar: {_truncate(grammar)}")

        # Verify the incoming grammar
        verify_grammar(grammar, target)

        _print_example(self._logger, random_sentence(grammar, target))

        self._feedback.clear()
        goal = Query.Goal(description=description, grammar=grammar, target=target)
        goal_future = self._client.send_goal_async(goal, feedback_callback=self._feedback_callback)
        answer = self._wait_for_result_and_get(goal_future, timeout=timeout)

        self.last_talker_id = answer.talker_id  # Keep track of the last talker_id

        result = result_from_ros(answer)
        _print_result(self._logger, result)
        return result
