"""Mock of the restart service of dragonfly_speech_recognition, for simulation."""

from __future__ import annotations

from typing import TYPE_CHECKING

from std_srvs.srv import Empty

from hmi.nodes import run_node

if TYPE_CHECKING:
    from rclpy.node import Node


class DragonFlyRestartMock:
    """Offers the ~/restart_node service, which does nothing."""

    def __init__(self, node: Node) -> None:
        """Create the ~/restart_node service.

        Args:
            node: The node of the service
        """
        node.get_logger().info("starting the restart mock")
        self.restart_srv = node.create_service(Empty, "~/restart_node", self.restart)

    @staticmethod
    def restart(_request: Empty.Request, response: Empty.Response) -> Empty.Response:
        """Do nothing."""
        return response


def main() -> None:
    """Run the restart mock."""
    run_node("dragonfly_restart_mock", DragonFlyRestartMock)


if __name__ == "__main__":
    main()
