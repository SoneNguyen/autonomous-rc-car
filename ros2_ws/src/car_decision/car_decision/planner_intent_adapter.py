"""Convert short-lived behavior intent and POV lane perception into a drive target."""

from __future__ import annotations

import json
from typing import Any

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock as ClockMessage
from std_msgs.msg import String

from .evidence_common import load_yaml, value_of
from .lane_follower import LaneFollowerController, target_drive  # noqa: F401


class PlannerIntentAdapter(Node):
    def __init__(self) -> None:
        super().__init__("planner_intent_adapter")
        for name, default in (
            ("scenario_path", ""),
            ("profile_path", ""),
            ("vehicle_geometry_path", ""),
            ("decision_path", ""),
        ):
            self.declare_parameter(name, default)
        paths = {
            name: str(self.get_parameter(name).value)
            for name in ("scenario_path", "profile_path", "vehicle_geometry_path", "decision_path")
        }
        if not all(paths.values()):
            raise ValueError("planner intent adapter requires scenario, profile, vehicle geometry, and decision config")
        self.scenario = load_yaml(paths["scenario_path"])
        self.profile = json.loads(open(paths["profile_path"], encoding="utf-8").read())
        self.entry_speed = float(value_of(self.scenario["entry_speed_mps"]))
        steering_cfg = self.profile.get("vehicle_profile", {}).get("steering", {})
        max_steer = float(
            value_of(steering_cfg["effective_center_wheel_limit_rad"])
            if "effective_center_wheel_limit_rad" in steering_cfg
            else 0.45
        )
        self.controller = LaneFollowerController(
            max_steering_angle_rad=max_steer,
        )
        self._lane: dict[str, Any] | None = None
        self._camera_sim_time_ns = 0
        self._intent: dict[str, Any] | None = None
        self._sim_time_ns = 0
        self.create_subscription(String, "/decision/evidence/camera", self._on_camera, qos_profile_sensor_data)
        self.create_subscription(String, "/decision/planner_intent", self._on_intent, 10)
        self.create_subscription(ClockMessage, "/clock", self._on_clock, qos_profile_sensor_data)
        self._publisher = self.create_publisher(String, "/decision/target_drive", 10)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._timer = self.create_timer(0.05, self._publish_target, clock=self._steady_clock)

    def _on_clock(self, message: ClockMessage) -> None:
        self._sim_time_ns = int(message.clock.sec) * 1_000_000_000 + int(message.clock.nanosec)

    def _on_camera(self, message: String) -> None:
        try:
            record = json.loads(message.data)
            if record.get("valid") and record.get("freshness", {}).get("state") == "fresh":
                self._lane = record.get("evidence", {}).get("lane")
                self._camera_sim_time_ns = int(record.get("sim_time_ns", 0))
        except (json.JSONDecodeError, KeyError, TypeError, ValueError):
            return

    def _on_intent(self, message: String) -> None:
        try:
            self._intent = json.loads(message.data)
        except json.JSONDecodeError:
            self._intent = None

    def _publish_target(self) -> None:
        now_ns = self._sim_time_ns or max(
            self._camera_sim_time_ns,
            int(self._intent.get("sim_time_ns", 0)) if self._intent else 0,
        )
        target: dict[str, Any] = {"speed_mps": 0.0, "steering_angle_rad": 0.0, "valid_until_ns": now_ns}
        if self._lane is not None and self._intent is not None:
            target.update(
                self.controller.step(
                    lane=self._lane,
                    intent=self._intent,
                    entry_speed_mps=self.entry_speed,
                    now_ns=now_ns,
                )
            )
            target["valid_until_ns"] = int(self._intent.get("valid_until_ns", now_ns))
            target["run_id"] = self._intent.get("run_id")
        target["sim_time_ns"] = now_ns
        message = String()
        message.data = json.dumps(target, sort_keys=True, separators=(",", ":"), allow_nan=False)
        self._publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlannerIntentAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
