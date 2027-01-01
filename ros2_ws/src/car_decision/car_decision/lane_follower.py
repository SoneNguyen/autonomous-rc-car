"""Waypoint-free POV lane-midpoint controller with crosswalk and avoidance handling."""

from __future__ import annotations

from typing import Any


class LaneFollowerController:
    """Stateful POV lane-midpoint follower with EMA smoothing and steering rate limiting."""

    def __init__(
        self,
        *,
        max_steering_angle_rad: float = 0.45,
        kp_lateral: float = 0.65,
        kd_lateral: float = 0.04,
        k_heading: float = 0.30,
        ema_alpha: float = 0.65,
        lane_loss_grace_ns: int = 350_000_000,
    ) -> None:
        self.max_steering_angle_rad = float(max_steering_angle_rad)
        self.kp_lateral = float(kp_lateral)
        self.kd_lateral = float(kd_lateral)
        self.k_heading = float(k_heading)
        self.ema_alpha = float(ema_alpha)
        self.lane_loss_grace_ns = int(lane_loss_grace_ns)

        self._filtered_offset: float | None = None
        self._last_offset: float | None = None
        self._last_time_ns: int | None = None
        self._last_valid_lane_ns: int | None = None
        self._last_steering_rad: float = 0.0
        self._has_steered: bool = False

    def reset(self) -> None:
        self._filtered_offset = None
        self._last_offset = None
        self._last_time_ns = None
        self._last_valid_lane_ns = None
        self._last_steering_rad = 0.0
        self._has_steered = False

    def _clamp_steer(self, angle_rad: float) -> float:
        return max(-self.max_steering_angle_rad, min(self.max_steering_angle_rad, angle_rad))

    def step(
        self,
        *,
        lane: dict[str, Any] | None,
        intent: dict[str, Any] | None,
        entry_speed_mps: float,
        now_ns: int,
    ) -> dict[str, float]:
        """Compute speed and steering directly from POV lane perception and intent."""
        if not intent or int(intent.get("valid_until_ns", -1)) < now_ns or not intent.get("behavior"):
            return {"speed_mps": 0.0, "steering_angle_rad": 0.0}
        behavior = str(intent["behavior"])
        if behavior == "STOP":
            return {"speed_mps": 0.0, "steering_angle_rad": 0.0}
        if not lane:
            return {"speed_mps": 0.0, "steering_angle_rad": 0.0}

        speed_cap = max(0.0, float(intent.get("speed_cap_mps", entry_speed_mps)))
        base_speed = min(float(entry_speed_mps), speed_cap)

        detected = bool(lane.get("detected", False))
        crosswalk = bool(lane.get("crosswalk_detected", False)) or lane.get("marking") == "crosswalk"

        if detected:
            self._last_valid_lane_ns = now_ns
            raw_offset = float(lane.get("midpoint_offset_norm", 0.0))
            heading_err = float(lane.get("heading_error_rad", 0.0))

            side = intent.get("preferred_side", "none")
            if behavior in {"AVOID_LEFT", "AVOID_RIGHT", "CAUTION"} and side in {"left", "right"}:
                side_sign = 1.0 if side == "left" else -1.0
                raw_offset = max(-1.0, min(1.0, raw_offset + 0.45 * side_sign))

            # Only update derivative when the lane measurement actually changes (avoids 20Hz/15Hz jitter).
            d_offset = 0.0
            if self._last_offset is None:
                self._last_offset = raw_offset
                self._last_time_ns = now_ns
            elif abs(raw_offset - self._last_offset) > 1e-6 and self._last_time_ns is not None and now_ns > self._last_time_ns:
                dt = (now_ns - self._last_time_ns) / 1e9
                if dt > 1e-4:
                    d_offset = (raw_offset - self._last_offset) / dt
                self._last_offset = raw_offset
                self._last_time_ns = now_ns

            raw_steer = (
                self.kp_lateral * raw_offset
                + self.kd_lateral * d_offset
                + self.k_heading * heading_err
            )
            raw_steer = self._clamp_steer(raw_steer)
            if not self._has_steered:
                steer = raw_steer
                self._has_steered = True
            else:
                steer = self.ema_alpha * raw_steer + (1.0 - self.ema_alpha) * self._last_steering_rad
            steer = self._clamp_steer(steer)
            self._last_steering_rad = steer

            turn_scale = 1.0 - 0.45 * min(1.0, abs(steer) / max(1e-6, self.max_steering_angle_rad))
            speed = base_speed * turn_scale
            if crosswalk:
                speed = min(speed, entry_speed_mps * 0.6)
            return {"speed_mps": speed, "steering_angle_rad": steer}

        if self._last_valid_lane_ns is not None and (now_ns - self._last_valid_lane_ns) <= self.lane_loss_grace_ns:
            return {"speed_mps": base_speed * 0.5, "steering_angle_rad": self._last_steering_rad}
        return {"speed_mps": 0.0, "steering_angle_rad": 0.0}


def target_drive(
    *,
    lane: dict[str, Any] | None,
    intent: dict[str, Any],
    entry_speed_mps: float,
    now_ns: int,
    max_steering_angle_rad: float = 0.45,
) -> dict[str, float]:
    """Stateless single-step POV lane-midpoint drive target."""
    controller = LaneFollowerController(max_steering_angle_rad=max_steering_angle_rad)
    return controller.step(
        lane=lane,
        intent=intent,
        entry_speed_mps=entry_speed_mps,
        now_ns=now_ns,
    )
