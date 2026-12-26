from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING, Callable

import pytest
from action_msgs.msg import GoalStatus
from hmi_interfaces.action import Query
from rclpy.action import ActionClient

from hmi import AbstractHMIServer, Client, HMIResult, HMITimeoutError

if TYPE_CHECKING:
    from rclpy.node import Node

GRAMMAR = "T -> yes | no"


class AnswerServer(AbstractHMIServer):
    """Answers with the answer, or None, after waiting until the event is set, or until it is preempted."""

    def __init__(self, node: Node, name: str, answer: HMIResult | None) -> None:
        """Create the server."""
        super().__init__(node, name)
        self.answer = answer
        self.release = threading.Event()
        self.release.set()
        self.started = threading.Event()
        self.preempted = threading.Event()

    def _determine_answer(
        self,
        description: str,  # noqa: ARG002
        grammar: str,  # noqa: ARG002
        target: str,  # noqa: ARG002
        is_preempt_requested: Callable[[], bool],
    ) -> HMIResult | None:
        self.started.set()
        while not self.release.wait(0.01):
            if is_preempt_requested():
                self.preempted.set()
                return None
        return self.answer


class FailingServer(AbstractHMIServer):
    def _determine_answer(
        self,
        description: str,  # noqa: ARG002
        grammar: str,  # noqa: ARG002
        target: str,  # noqa: ARG002
        is_preempt_requested: Callable[[], bool],  # noqa: ARG002
    ) -> HMIResult | None:
        msg = "Something went wrong"
        raise RuntimeError(msg)


def test_invalid_server() -> None:
    """A server without _determine_answer can't be created."""

    class HMIServer(AbstractHMIServer):
        pass

    with pytest.raises(TypeError):
        HMIServer()  # type: ignore[abstract, call-arg]


def test_client_requires_name_or_action_client(node: Node) -> None:
    """The client needs a name or an action client, not both."""
    with pytest.raises(ValueError, match="not both"):
        Client(node)
    with pytest.raises(ValueError, match="not both"):
        Client(node, "hmi", ActionClient(node, Query, "hmi"))


def test_query_succeeds(node: Node) -> None:
    """The answer of the server is the result of the query."""
    AnswerServer(node, "hmi_answer", HMIResult("yes", {"answer": "yes"}))
    client = Client(node, "hmi_answer")
    result = client.query("Yes or no?", GRAMMAR, "T", timeout=5)
    assert result == HMIResult("yes", {"answer": "yes"})
    assert client.last_talker_id == ""


def test_query_without_answer_fails(node: Node) -> None:
    """No answer aborts the goal, which fails the query."""
    AnswerServer(node, "hmi_none", None)
    client = Client(node, "hmi_none")
    with pytest.raises(HMITimeoutError, match="ABORTED"):
        client.query("Yes or no?", GRAMMAR, "T", timeout=5)


def test_query_exception_aborts(node: Node) -> None:
    """An exception in _determine_answer aborts the goal."""
    FailingServer(node, "hmi_failing")
    client = Client(node, "hmi_failing")
    with pytest.raises(HMITimeoutError, match="ABORTED"):
        client.query("Yes or no?", GRAMMAR, "T", timeout=5)


def test_query_timeout_cancels(node: Node) -> None:
    """A query without feedback is canceled after its timeout."""
    server = AnswerServer(node, "hmi_slow", HMIResult("yes", {}))
    server.release.clear()
    client = Client(node, "hmi_slow")
    start = time.monotonic()
    with pytest.raises(HMITimeoutError, match="time limit"):
        client.query("Yes or no?", GRAMMAR, "T", timeout=0.5)
    assert time.monotonic() - start < 3.0
    assert server.preempted.wait(1.0)


def test_new_goal_preempts(node: Node) -> None:
    """A new goal aborts the executing goal, and is executed after it."""
    server = AnswerServer(node, "hmi_preempt", HMIResult("yes", {}))
    server.release.clear()
    action_client = ActionClient(node, Query, "hmi_preempt")
    assert action_client.wait_for_server(timeout_sec=5.0)

    def send() -> object:
        future = action_client.send_goal_async(Query.Goal(description="q", grammar=GRAMMAR, target="T"))
        end = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        goal_handle = future.result()
        assert goal_handle is not None
        assert goal_handle.accepted
        return goal_handle

    first = send()
    assert server.started.wait(5.0)
    second = send()
    first_result = first.get_result_async()  # type: ignore[attr-defined]
    end = time.monotonic() + 5.0
    while not first_result.done() and time.monotonic() < end:
        time.sleep(0.01)
    assert first_result.result().status == GoalStatus.STATUS_ABORTED
    assert server.preempted.wait(1.0)

    server.release.set()
    second_result = second.get_result_async()  # type: ignore[attr-defined]
    end = time.monotonic() + 5.0
    while not second_result.done() and time.monotonic() < end:
        time.sleep(0.01)
    assert second_result.result().status == GoalStatus.STATUS_SUCCEEDED
    assert second_result.result().result.sentence == "yes"
