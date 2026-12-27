"""A HMI server that answers with the data of a QR code in the camera image."""

from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING, Callable

from cv_bridge import CvBridge
from pyzbar.pyzbar import decode as qr_decode
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage

from hmi import AbstractHMIServer, HMIResult
from hmi.common import parse_sentence
from hmi.nodes import run_node

if TYPE_CHECKING:
    from numpy import ndarray
    from rclpy.node import Node
    from rclpy.subscription import Subscription


def calc_area_percentage(qr_image: ndarray, qr_code_rect: tuple) -> float:
    """Calculate the percentage of the image occupied by the QR code.

    Args:
        qr_image: The image containing the QR code
        qr_code_rect: The bounding box around the QR code: x, y, width, height
    """
    _, _, w, h = qr_code_rect

    # Calculate the area of the QR code
    qr_code_area = w * h

    # Calculate the total area of the image
    total_image_area = qr_image.shape[0] * qr_image.shape[1]

    # Calculate the percentage of the image occupied by the QR code
    percentage: float = (qr_code_area / total_image_area) * 100
    return percentage


class QRCodeDecode(AbstractHMIServer):
    """Answers a query with the data of the QR code in the ~/image topic, the largest one if there are more."""

    def __init__(self, node: Node, name: str, image_loop_rate: float = 2.0, loop_rate: float = 1.0) -> None:
        """Create the HMI server.

        Args:
            node: The node of the action server
            name: The name of the action
            image_loop_rate: Rate [Hz] at which images are decoded
            loop_rate: Rate [Hz] at which is checked whether a QR code is found

        Raises:
            ValueError: A rate is not positive
        """
        if not image_loop_rate > 0:
            msg = "image_loop_rate must be greater than 0"
            raise ValueError(msg)
        if not loop_rate > 0:
            msg = "loop_rate must be greater than 0"
            raise ValueError(msg)

        super().__init__(node, name)

        # Image
        self._image_sub: Subscription | None = None

        self._cv_bridge = CvBridge()

        self._new_image_time_stamp_threshold: Time = node.get_clock().now()
        self._image_time_stamp_difference = Duration(seconds=1.0 / image_loop_rate)
        self._loop_rate: float = loop_rate

        self._lock = threading.Lock()
        self._results: list[str] = []

    def decode_qr_code(self, image: ndarray) -> str:
        """Decode the largest QR code in the image, returns an empty string if there is none.

        Args:
            image: The image to decode
        """
        logger = self._node.get_logger()
        qr_list = qr_decode(image)  # Gets all QR codes in the image

        # Sorts the QR codes by the percentage of the image they occupy
        qr_list_area_percentage = sorted(
            ((calc_area_percentage(image, qr_i.rect), qr_i) for qr_i in qr_list), key=lambda x: x[0], reverse=True
        )
        logger.debug(
            f"QR code area percentage(s): {[area_percentage for area_percentage, _ in qr_list_area_percentage]}"
        )
        if not qr_list_area_percentage:
            logger.debug("No QR code found")
            return ""

        area_percentage, qr = qr_list_area_percentage[0]
        qr_data: str = qr.data.decode("utf-8")
        logger.debug(f"Found QR code ({area_percentage}%): {qr_data}")
        return qr_data

    def _image_callback(self, msg: CompressedImage) -> None:
        # Will be called every time a new image is received
        stamp = Time.from_msg(msg.header.stamp, clock_type=self._new_image_time_stamp_threshold.clock_type)
        if stamp < self._new_image_time_stamp_threshold:
            return

        self._new_image_time_stamp_threshold = stamp + self._image_time_stamp_difference
        image = self._cv_bridge.compressed_imgmsg_to_cv2(msg)
        result = self.decode_qr_code(image)

        # If we see a QR code
        if result:
            with self._lock:
                self._results.append(result)

    def _determine_answer(
        self,
        description: str,  # noqa: ARG002
        grammar: str,
        target: str,
        is_preempt_requested: Callable[[], bool],
    ) -> HMIResult | None:
        logger = self._node.get_logger()
        self._image_sub = self._node.create_subscription(CompressedImage, "~/image", self._image_callback, 1)
        logger.debug(f"QRCodeDecode: subscribed to {self._image_sub.topic_name}")

        try:
            # Waits for _image_callback to find a QR code
            while not is_preempt_requested():
                with self._lock:
                    results = list(self._results)
                if results:
                    break
                logger.debug("Waiting for QR code data...")
                time.sleep(1.0 / self._loop_rate)
            else:
                return None
        finally:
            self.reset_server()

        # check if all results are the same
        if (num_results := len(set(results))) != 1:
            logger.warning(f"Found '{num_results}' different codes")
            return None

        qr_code_data = results[0]
        logger.info(f"QR code data: {qr_code_data}")
        semantics = parse_sentence(qr_code_data, grammar, target)
        logger.info(f"Parsed semantics: {semantics}")
        return HMIResult(qr_code_data, semantics)

    def reset_server(self) -> None:
        """Unsubscribe from the image topic and clear the results."""
        if self._image_sub is not None:
            self._node.destroy_subscription(self._image_sub)
            self._image_sub = None
        with self._lock:
            self._results = []


def main() -> None:
    """Run the QR code HMI server."""
    run_node("qr_code_decode", lambda node: QRCodeDecode(node, node.get_fully_qualified_name()))


if __name__ == "__main__":
    main()
