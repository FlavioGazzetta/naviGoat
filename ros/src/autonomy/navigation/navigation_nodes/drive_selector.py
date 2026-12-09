"""Select one drive source before the base; no ROS dependencies.

Nav2 publishes its existing /cmd_vel. Only this selector's ROS wrapper publishes
/cmd_vel_selected, which the managed base consumes. Following candidates carry
the middleman's request ID so old sessions cannot restart motion.
"""

import math


ZERO = (0.0, 0.0)


class DriveSelector:
    def __init__(self, teleop_timeout=0.5, following_timeout=0.25):
        if any(not math.isfinite(v) or v <= 0 for v in (teleop_timeout, following_timeout)):
            raise ValueError("Drive timeouts must be finite and positive")
        self.teleop_timeout = teleop_timeout
        self.following_timeout = following_timeout
        self.backend = "nav2"
        self.request_id = None
        self.follow_requested = False
        self._seen_requests = set()
        self.mode = "auto"
        self.last_received = None
        self.moving = False

    def _select(self):
        self.mode = "following" if self.follow_requested and self.backend == "velocity" else "auto"
        self.last_received = None
        self.moving = False

    def set_backend(self, backend):
        if backend not in ("nav2", "velocity"):
            raise ValueError("Unknown following backend")
        if backend == self.backend:
            return False
        self.backend = backend
        if self.mode not in ("manual", "stopped"):
            self._select()
        return True

    def mode_command(self, payload):
        if not isinstance(payload, dict) or not isinstance(payload.get("mode"), str) or not isinstance(payload.get("stop"), bool):
            raise ValueError("Invalid mode command")
        mode = payload["mode"]
        request = payload.get("request_id")
        if mode == "follow" and not payload["stop"]:
            if not isinstance(request, str) or not request:
                raise ValueError("Following needs a request ID")
            if request in self._seen_requests:
                return False  # duplicates cannot restart an ended session
            self._seen_requests.add(request)
            self.follow_requested, self.request_id = True, request
            self._select()
        else:
            self.follow_requested, self.request_id = False, None
            self.mode = "manual" if mode == "manual" and not payload["stop"] else "auto"
            if payload["stop"] or mode == "help":
                self.mode = "stopped"
            self.last_received, self.moving = None, False
        return True

    def manual_command(self, mode):
        if mode not in ("auto", "manual"):
            raise ValueError("Use auto or manual")
        self.follow_requested, self.request_id = False, None
        self.mode = mode
        self.last_received, self.moving = None, False

    def suspend(self):
        self.follow_requested, self.request_id = False, None
        self.mode = "stopped"
        self.last_received, self.moving = None, False

    @staticmethod
    def valid_velocity(linear, angular):
        try:
            return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                       for v in (linear, angular))
        except OverflowError:
            return False

    def velocity(self, source, linear, angular, now_s, request_id=None):
        wanted = {"nav2": "auto", "manual": "manual", "velocity": "following"}
        if self.mode != wanted.get(source):
            return None
        if source == "velocity" and request_id != self.request_id:
            return None
        if not self.valid_velocity(linear, angular):
            self.moving = False
            return ZERO
        if source == "velocity":
            # Initial comparison limits, independent of Nav2's larger limits.
            linear = min(0.2, max(0.0, linear))
            angular = min(0.5, max(-0.5, angular))
        self.last_received = now_s
        self.moving = linear != 0 or angular != 0
        return linear, angular

    def watchdog(self, now_s):
        timeout = {"manual": self.teleop_timeout, "following": self.following_timeout}.get(self.mode)
        if timeout is not None and self.moving and self.last_received is not None and now_s - self.last_received > timeout:
            if self.mode == 'following':
                self.suspend()  # a delayed packet must not restart a timed-out session
            else:
                self.moving = False
            return ZERO
        return None
