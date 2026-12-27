"""A HMI server that always responds with the same result."""

from __future__ import annotations

from typing import Callable

from hmi import AbstractHMIServer, HMIResult
from hmi.nodes import run_node


class NoopServer(AbstractHMIServer):
    """Answers every query with "sentence" and empty semantics."""

    def _determine_answer(
        self,
        description: str,  # noqa: ARG002
        grammar: str,  # noqa: ARG002
        target: str,  # noqa: ARG002
        is_preempt_requested: Callable[[], bool],  # noqa: ARG002
    ) -> HMIResult | None:
        return HMIResult("sentence", {})


def main() -> None:
    """Run the noop HMI server."""
    run_node("noop_server", lambda node: NoopServer(node, node.get_fully_qualified_name()))


if __name__ == "__main__":
    main()
