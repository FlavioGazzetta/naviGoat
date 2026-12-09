"""Reactive camera-relative following, independent of Nav2 and ROS.

Adapted from the archived velocity prototype. Range is horizontal radial range,
matching the Nav2 preview backend. Camera forward/left must align with robot
forward/left; this does not compensate tracking for robot motion or avoid obstacles.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class VelocityCommand:
    linear_mps: float = 0.0
    angular_rps: float = 0.0


@dataclass(frozen=True)
class VelocityConfig:
    distance_m: float = 0.4
    tolerance_m: float = 0.05
    max_linear_mps: float = 0.2
    max_angular_rps: float = 0.5
    distance_gain: float = 0.7
    bearing_gain: float = 1.0
    linear_acceleration_mps2: float = 0.4
    angular_acceleration_rps2: float = 1.0
    turn_in_place_rad: float = math.pi / 6

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError("Velocity parameters must be finite and positive")
        if self.tolerance_m >= self.distance_m:
            raise ValueError("Tolerance must be smaller than following distance")
        if self.turn_in_place_rad >= math.pi / 2:
            raise ValueError("Turn threshold must be less than 90 degrees")


class VelocityController:
    def __init__(self, config=None):
        self.config = config if config is not None else VelocityConfig()
        self.stop()

    def stop(self):
        """Immediately clear speed and acceleration history on loss/stop/hold."""
        self.command = VelocityCommand()
        self._last_time = None
        return self.command

    def update(self, forward_m, lateral_m, now_s):
        if (not all(math.isfinite(v) for v in (forward_m, lateral_m, now_s))
                or forward_m <= 0
                or (self._last_time is not None and now_s < self._last_time)):
            self.stop()
            raise ValueError("Fresh finite position and monotonic time required")
        cfg = self.config
        distance = math.hypot(forward_m, lateral_m)
        if distance <= cfg.distance_m + cfg.tolerance_m:
            return self.stop()
        dt = 0 if self._last_time is None else min(now_s - self._last_time, 0.1)
        self._last_time = now_s
        bearing = math.atan2(lateral_m, forward_m)
        angular = max(-cfg.max_angular_rps, min(cfg.max_angular_rps, cfg.bearing_gain * bearing))
        linear = min(cfg.max_linear_mps, cfg.distance_gain * (distance - cfg.distance_m))
        linear = 0.0 if abs(bearing) >= cfg.turn_in_place_rad else linear * math.cos(bearing)

        def limit(current, desired, acceleration):
            # Acceleration is bounded; reduction of forward speed is prompt.
            if desired == 0 or (current * desired >= 0 and abs(desired) < abs(current)):
                return desired
            step = acceleration * dt
            return current + max(-step, min(step, desired - current))

        self.command = VelocityCommand(
            limit(self.command.linear_mps, linear, cfg.linear_acceleration_mps2),
            limit(self.command.angular_rps, angular, cfg.angular_acceleration_rps2))
        return self.command
