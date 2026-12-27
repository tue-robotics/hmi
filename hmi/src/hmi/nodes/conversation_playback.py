"""A HMI server that answers with the next sentence of a fixed conversation."""

from __future__ import annotations

import time
from typing import TYPE_CHECKING, Callable

from hmi import AbstractHMIServer, HMIResult
from hmi.common import parse_sentence
from hmi.nodes import run_node

if TYPE_CHECKING:
    from collections.abc import Iterable

    from rclpy.node import Node

CONVERSATION = (
    "Amigo",
    # What can I do for you?
    "Could you pinpoint jennifer grasp a tableware from the desk and bring it to me",
    # "I heard ... is this correct?"
    "Yes",
    # "I don't have enough info, ..."
    "Bedroom",
    # "Is this correct?"
    "Yes",
    # "I don't have enough info ..."
    "Bookcase",
    # "Is this correct?"
    "Yes",
)


class ConversationPlayback(AbstractHMIServer):
    """Answers every query with the next sentence of the conversation, after wait_time seconds."""

    def __init__(
        self, node: Node, name: str, conversation: Iterable[str] = CONVERSATION, wait_time: float = 1.0
    ) -> None:
        """Create the HMI server.

        Args:
            node: The node of the action server
            name: The name of the action
            conversation: The sentences to answer with, in order
            wait_time: Time [s] to wait before answering
        """
        super().__init__(node, name)
        self._conversation = iter(conversation)
        self._wait_time = wait_time
        self.conversation_done = False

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
        while time.monotonic() < end and not is_preempt_requested():
            time.sleep(0.1)

        if self.conversation_done:
            logger.warning("Conversation ended")
            return None

        try:
            sentence = next(self._conversation)
        except StopIteration:
            self.conversation_done = True
            return None

        logger.info(f"Next step in conversation: {sentence}")
        semantics = parse_sentence(sentence, grammar, target)
        logger.info(f"Parsed semantics: {semantics}")
        return HMIResult(sentence, semantics)


def main() -> None:
    """Run the conversation playback HMI server."""
    run_node("conversation_playback", lambda node: ConversationPlayback(node, node.get_fully_qualified_name()))


if __name__ == "__main__":
    main()
