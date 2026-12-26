"""The executables of the hmi package."""

from __future__ import annotations

from typing import Callable

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node


def run_node(node_name: str, setup: Callable[[Node], object], args: list[str] | None = None) -> None:
    """Initialize rclpy, create the node, call setup with it and spin it in a MultiThreadedExecutor until shutdown.

    Args:
        node_name: The default name of the node
        setup: Called with the node, e.g. to create the HMI server; the returned object is kept alive while spinning
        args: The command line arguments, sys.argv when None
    """
    rclpy.init(args=args)
    node = Node(node_name)
    try:
        _keep_alive = setup(node)
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
