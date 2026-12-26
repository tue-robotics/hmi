"""Ask a question through the HMI from the command line."""

from __future__ import annotations

import argparse
import sys
import threading
from pathlib import Path
from typing import TYPE_CHECKING

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from hmi import Client, HMITimeoutError

if TYPE_CHECKING:
    from collections.abc import Sequence


def read_valid_file(p: argparse.ArgumentParser, arg: str) -> str:
    """Read the file, or stop with an error if it doesn't exist."""
    path = Path(arg)
    if not path.exists():
        p.error(f"The file {arg} does not exist!")
    return path.read_text()


def parse_args(args: Sequence[str]) -> argparse.Namespace:
    """Parse the command line arguments, without the ROS arguments."""
    parser = argparse.ArgumentParser(description="Ask a question through the HMI")
    parser.add_argument("-s", "--server", nargs="?", default="hmi", help="Query action server")
    parser.add_argument("--grammar", type=str)
    parser.add_argument("--grammar-file", type=lambda x: read_valid_file(parser, x))
    parser.add_argument("--timeout", type=float, default=10.0, help="Timeout [s], extended by feedback")
    parser.add_argument("target", type=str)
    parsed = parser.parse_args(args)

    # Verify the specified grammar
    if (parsed.grammar_file and parsed.grammar) or (parsed.grammar_file is None and parsed.grammar is None):
        parser.error("Please specify either a grammar string using --grammar or a grammar file using --grammar-file")
    return parsed


def main(args: list[str] | None = None) -> int:
    """Ask the question, returns 0 when it is answered."""
    argv = sys.argv if args is None else args
    parsed = parse_args(remove_ros_args(argv)[1:])
    grammar = parsed.grammar_file or parsed.grammar

    rclpy.init(args=argv)
    node = Node("test_query")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        hmi = Client(node, parsed.server)
        hmi.query(description="", grammar=grammar, target=parsed.target, timeout=parsed.timeout)
    except HMITimeoutError:
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        spin_thread.join(timeout=1.0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
