from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING, Callable

import pytest

from hmi import AbstractHMIServer, Client, HMIResult, HMITimeoutError
from hmi.nodes.multi_client import MultiClient

if TYPE_CHECKING:
    from rclpy.node import Node

GRAMMAR = "T -> yes | no"


class Server(AbstractHMIServer):
    """Answers with the answer, or waits until it is preempted when the answer is None."""

    def __init__(self, node: Node, name: str, answer: HMIResult | None) -> None:
        """Create the server."""
        super().__init__(node, name)
        self.answer = answer
        self.preempted = threading.Event()

    def _determine_answer(
        self,
        description: str,  # noqa: ARG002
        grammar: str,  # noqa: ARG002
        target: str,  # noqa: ARG002
        is_preempt_requested: Callable[[], bool],
    ) -> HMIResult | None:
        if self.answer is not None:
            return self.answer
        while not is_preempt_requested():
            time.sleep(0.01)
        self.preempted.set()
        return None


def test_multi_client_takes_first_answer(node: Node, namespace: str) -> None:
    """The first answer is the result, the other servers are canceled."""
    multi_client_name = f"{namespace}/hmi"
    MultiClient(node, multi_client_name, f"{namespace}/hmi")
    answering = Server(node, f"{namespace}/hmi/answering", HMIResult("no", {"answer": "no"}))
    silent = Server(node, f"{namespace}/hmi/silent", None)
    assert answering is not silent

    client = Client(node, multi_client_name)
    result = client.query("Yes or no?", GRAMMAR, "T", timeout=5)
    assert result == HMIResult("no", {"answer": "no"})
    assert silent.preempted.wait(5.0)


def test_multi_client_without_servers_fails(node: Node, namespace: str) -> None:
    """Without servers, the goal is aborted."""
    multi_client_name = f"{namespace}/empty_hmi"
    MultiClient(node, multi_client_name, f"{namespace}/empty_hmi")
    client = Client(node, multi_client_name)
    with pytest.raises(HMITimeoutError, match="ABORTED"):
        client.query("Yes or no?", GRAMMAR, "T", timeout=5)
