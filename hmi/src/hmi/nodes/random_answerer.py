"""A HMI server that answers with a random sentence of the grammar, after a few seconds."""

from __future__ import annotations

import time
from typing import TYPE_CHECKING, Callable

from hmi import AbstractHMIServer, HMIResult
from hmi.common import parse_sentence, random_sentence
from hmi.nodes import run_node

if TYPE_CHECKING:
    from rclpy.node import Node


class RandomAnswerer(AbstractHMIServer):
    """Answers every query with a random sentence of its grammar, after wait_time seconds."""

    def __init__(self, node: Node, name: str, wait_time: float = 5.0) -> None:
        """Create the HMI server.

        Args:
            node: The node of the action server
            name: The name of the action
            wait_time: Time [s] to wait before answering
        """
        super().__init__(node, name)
        self._wait_time = wait_time

    def _determine_answer(
        self,
        description: str,  # noqa: ARG002
        grammar: str,
        target: str,
        is_preempt_requested: Callable[[], bool],
    ) -> HMIResult | None:
        logger = self._node.get_logger()
        logger.info(f"Waiting for {self._wait_time} seconds")
        end = time.monotonic() + self._wait_time
        while time.monotonic() < end:
            if is_preempt_requested():
                return None
            time.sleep(0.1)

        sentence = random_sentence(grammar, target)
        logger.info(f"Generated random sentence: {sentence}")

        semantics = parse_sentence(sentence, grammar, target)
        logger.info(f"Parsed semantics: {semantics}")

        return HMIResult(sentence, semantics)


def main() -> None:
    """Run the random answerer, with the parameter wait_time [s]."""

    def setup(node: Node) -> RandomAnswerer:
        wait_time = node.declare_parameter("wait_time", 5.0).get_parameter_value().double_value
        return RandomAnswerer(node, node.get_fully_qualified_name(), wait_time=wait_time)

    run_node("random_answerer", setup)


if __name__ == "__main__":
    main()
