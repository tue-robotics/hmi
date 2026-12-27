from __future__ import annotations

import os
import threading
from typing import TYPE_CHECKING

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

if TYPE_CHECKING:
    from collections.abc import Iterator


@pytest.fixture
def namespace() -> str:
    """A namespace of this test process, so tests running at the same time don't see each other."""
    return f"/test_hmi_{os.getpid()}"


@pytest.fixture
def node(namespace: str) -> Iterator[Node]:
    """A node, spun by a MultiThreadedExecutor in another thread."""
    context = rclpy.Context()
    rclpy.init(context=context)
    test_node = Node("test_node", namespace=namespace, context=context)
    executor = MultiThreadedExecutor(context=context)
    executor.add_node(test_node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        yield test_node
    finally:
        executor.shutdown()
        test_node.destroy_node()
        rclpy.try_shutdown(context=context)
        spin_thread.join(timeout=5.0)
