"""Classify obstacles and optional lane markings from the front camera."""

from __future__ import annotations

import time

import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage, Image
from rclpy.qos import qos_profile_sensor_data

from .evidence_common import (
    classify_hsv_image,
    message_stamp_ns,
    value_of,
)
from .evidence_node_base import EvidenceNode, spin_node
from .lane_model import LaneModel


class CameraEvidenceNode(EvidenceNode):
    def __init__(self) -> None:
        super().__init__("camera", "/camera/image_raw", "sensor_msgs/msg/Image")
        camera = self.sensor_profile["presets"]["rc_car"]["sensors"]["camera"]
        self._horizontal_fov = float(value_of(camera["horizontal_fov_rad"]))
        model_dir = self.declare_parameter("lane_model_dir", "").value
        self._lane_model = LaneModel(model_dir) if model_dir else None
        self._bridge = CvBridge()
        self._preview_publisher = self.create_publisher(
            CompressedImage, "/decision/preview/camera", 1
        )
        # The small lane crop can be processed at the camera's full 15 Hz.
        self._processing_decimation = 1 if self._lane_model else 2
        self._source_frame_count = 0
        self._last_preview_wall_ns = 0
        self._preview_period_ns = 60_000_000 if self._lane_model else 200_000_000
        self._source_topic = "/camera/image_raw"
        self._message_type = "sensor_msgs/msg/Image"
        self._subscription = self.create_subscription(
            Image, self._source_topic, self._on_image, qos_profile_sensor_data
        )

    def _empty_payload(self):
        if self._lane_model is not None:
            return {"classifier": "lane_forest", "objects": [],
                    "lane": {"shape": "unknown", "marking": "unknown"}}
        return {"classifier": "hsv", "objects": []}

    def _on_image(self, message: Image) -> None:
        self._source_frame_count += 1
        if self._source_frame_count % self._processing_decimation:
            return
        now_ns = self.get_clock().now().nanoseconds
        if self.is_faulted(now_ns):
            return
        try:
            image = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            payload = self._empty_payload()
            if self._lane_model is not None:
                # On the lane circuit, colorful facades match the obstacle
                # course's red/orange/blue masks. Only classify the road.
                payload["lane"] = self._lane_model.classify(image)
            else:
                payload["objects"] = classify_hsv_image(image, self.decision, self._horizontal_fov)
            self._publish_preview(message, image, payload.get("lane"))
        except Exception as exc:
            self.get_logger().warning(f"camera frame could not be normalized: {exc}")
            return
        self.record_sample(
            payload,
            message_stamp_ns(message.header, now_ns),
            message.header.frame_id,
        )

    def _publish_preview(self, source: Image, image_bgr, lane=None) -> None:
        """Publish a small JPEG for the Gazebo sensor panel, never the run log."""
        if self._preview_publisher.get_subscription_count() == 0:
            return
        now_ns = time.monotonic_ns()
        if now_ns - self._last_preview_wall_ns < self._preview_period_ns:
            return
        height, width = image_bgr.shape[:2]
        target_width = min(320, int(width))
        target_height = max(1, round(height * target_width / max(1, width)))
        preview = cv2.resize(image_bgr, (target_width, target_height), interpolation=cv2.INTER_AREA)
        if lane:
            caption = f"{lane['shape'].upper()} / {lane['marking'].upper()}"
            width = cv2.getTextSize(caption, cv2.FONT_HERSHEY_SIMPLEX, 0.53, 1)[0][0]
            cv2.rectangle(preview, (6, 6), (width + 19, 33), (30, 30, 30), -1)
            cv2.putText(preview, caption, (12, 25), cv2.FONT_HERSHEY_SIMPLEX,
                        0.53, (255, 255, 255), 1, cv2.LINE_AA)
        ok, encoded = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 50])
        if not ok:
            return
        message = CompressedImage()
        message.header = source.header
        message.format = "jpeg"
        message.data = encoded.tobytes()
        self._preview_publisher.publish(message)
        self._last_preview_wall_ns = now_ns


def main(args=None) -> None:
    spin_node(CameraEvidenceNode, args)
