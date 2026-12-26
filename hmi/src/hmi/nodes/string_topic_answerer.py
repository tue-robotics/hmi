"""A HMI server that answers with the next string on a topic."""

from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING, Callable

from std_msgs.msg import String

from hmi import AbstractHMIServer, HMIResult
from hmi.common import parse_sentence
from hmi.nodes import run_node

if TYPE_CHECKING:
    from rclpy.node import Node


class StringTopicServer(AbstractHMIServer):
    """Answers a query with the first string on the string topic after the query arrived."""

    def __init__(self, node: Node, name: str) -> None:
        """Create the HMI server and subscribe to the string topic.

        Args:
            node: The node of the action server
            name: The name of the action
        """
        super().__init__(node, name)

        self._lock = threading.Lock()
        self._string: str | None = None
        self._string_sub = node.create_subscription(String, "string", self._string_callback, 1)
        node.get_logger().info(f"StringTopicServer: subscribed to {self._string_sub.topic_name}")

    def _string_callback(self, msg: String) -> None:
        with self._lock:
            self._string = msg.data

    def _take_string(self) -> str | None:
        with self._lock:
            string, self._string = self._string, None
        return string

    def _determine_answer(
        self,
        description: str,  # noqa: ARG002
        grammar: str,
        target: str,
        is_preempt_requested: Callable[[], bool],
    ) -> HMIResult | None:
        self._take_string()
        string = None
        while not is_preempt_requested() and not string:
            string = self._take_string()
            if not string:
                time.sleep(0.1)

        if not string:
            return None

        logger = self._node.get_logger()
        logger.info(f"Received string: '{string}'")
        semantics = parse_sentence(string, grammar, target)
        logger.info(f"Parsed semantics: {semantics}")
        return HMIResult(string, semantics)


def main() -> None:
    """Run the string topic HMI server."""
    run_node("string_topic_server", lambda node: StringTopicServer(node, node.get_fully_qualified_name()))


if __name__ == "__main__":
    main()
