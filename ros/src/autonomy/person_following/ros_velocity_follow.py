"""Independent velocity-following backend; preview by default, no Nav2 goals.

--execute-velocity publishes session-correlated velocity candidates to the robot's
drive selector. It never publishes /cmd_vel or /cmd_vel_selected itself.
Camera forward/left must align with the robot; the current planar tracker still
has its stationary-camera association limitation. No obstacle avoidance is added.
"""

from dataclasses import replace
import argparse
import json
import math
import signal
import time

from mode_bridge import FollowingModeBridge, ModeCommandError
from perception_adapter import PerceptionAdapter, PerceptionError
from state_machine import FollowingConfig, FollowingState, FollowingStateMachine
from velocity_controller import VelocityConfig, VelocityController


def positive_number(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError('Value must be finite and positive')
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute-velocity', action='store_true')
    parser.add_argument('--following-distance', type=positive_number, default=VelocityConfig().distance_m)
    parser.add_argument('--control-hz', type=positive_number, default=20.0)
    parser.add_argument('--input-timeout', type=positive_number, default=0.5)
    parser.add_argument('--loss-timeout', type=positive_number, default=2.0)
    parser.add_argument('--gate-timeout', type=positive_number, default=2.0)
    parser.add_argument('--topic', default='/social_perception/tracks')
    parser.add_argument('--mode-topic', default='/middleman/mode')
    parser.add_argument('--status-topic', default='/person_following/status')
    args, ros_args = parser.parse_known_args()
    try:
        tracking = FollowingConfig(input_timeout_s=args.input_timeout, loss_timeout_s=args.loss_timeout)
        velocity = VelocityConfig(distance_m=args.following_distance)
    except ValueError as exc:
        parser.error(str(exc))
    try:
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.clock import Clock, ClockType
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
        from std_srvs.srv import SetBool, Trigger
    except ImportError as exc:
        parser.exit(1, f'ROS 2 Jazzy environment required: {exc}\n')

    class VelocityFollowing(Node):
        def __init__(self):
            super().__init__('person_following_velocity')
            self.machine = FollowingStateMachine(config=tracking)
            self.bridge = FollowingModeBridge(self.machine)
            self.adapter = PerceptionAdapter(args.input_timeout)
            self.controller = VelocityController(velocity)
            self.pending = self.latest = None
            self.last_report = float('-inf')
            self.stopping = False
            self.gate_ready = False
            self.gate_future = None
            self.gate_started = None
            self.gate_generation = 0
            self.gate_future_generation = None
            self.preview_pub = self.create_publisher(Twist, '/person_following/velocity_preview', 1)
            self.status_pub = self.create_publisher(String, args.status_topic, 10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.backend_pub = self.create_publisher(String, '/person_following/backend', latched)
            self.backend_pub.publish(String(data='velocity'))
            self.drive_pub = self.create_publisher(String, '/person_following/velocity_command', 1)
            self.gate = self.create_client(Trigger, '/person_following/velocity_gate_ready')
            self.create_subscription(String, args.topic, self.on_tracks,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.create_subscription(String, args.mode_topic, self.on_mode, 10)
            self.create_subscription(String, '/navigation/cancel', self.on_cancel, 10)
            self.create_service(SetBool, '/person_following/set_enabled', self.on_enable)
            self.steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(1 / args.control_hz, self.tick, clock=self.steady)
            self.get_logger().info('VELOCITY EXECUTION ENABLED' if args.execute_velocity else 'VELOCITY PREVIEW ONLY')

        def reset_gate(self):
            self.gate_ready = False
            self.gate_started = None
            self.gate_generation += 1

        def publish_command(self, command, request_id=None):
            msg = Twist()
            msg.linear.x, msg.angular.z = command.linear_mps, command.angular_rps
            self.preview_pub.publish(msg)
            session = request_id or self.bridge.request_id
            if args.execute_velocity and session:
                # Explicit zeros are allowed while waiting for the gate handshake.
                if self.gate_ready or command.linear_mps == command.angular_rps == 0:
                    payload = dict(request_id=session, linear_mps=command.linear_mps,
                                   angular_rps=command.angular_rps)
                    self.drive_pub.publish(String(data=json.dumps(payload)))

        def halt(self, request_id=None):
            self.publish_command(self.controller.stop(), request_id)

        def on_mode(self, msg):
            if self.stopping:
                return
            old_session = self.bridge.request_id
            self.halt(old_session)
            self.pending = None
            try:
                output = self.bridge.handle_command(msg.data)
            except ModeCommandError as exc:
                output = self.bridge.reject_command()
                self.get_logger().error(str(exc))
            if self.bridge.request_id != old_session or output.state == FollowingState.IDLE:
                self.reset_gate()
            self.report(output, time.monotonic())

        def on_enable(self, request, response):
            if self.stopping or (request.data and args.execute_velocity and
                                 (self.machine.state == FollowingState.IDLE or not self.bridge.request_id)):
                response.success = False
                response.message = 'Use a middleman follow command to enable velocity execution'
                return response
            self.halt()
            self.pending = None
            output = self.bridge.set_enabled(request.data)
            self.report(output, time.monotonic())
            response.success, response.message = True, output.state.value
            return response

        def on_cancel(self, _msg):
            if self.stopping:
                return
            self.halt()
            self.reset_gate()
            self.report(self.bridge.set_enabled(False), time.monotonic())

        def on_tracks(self, msg):
            if self.stopping:
                return
            now = time.monotonic()
            try:
                frame = self.adapter.parse(msg.data,
                    source_now_s=self.get_clock().now().nanoseconds * 1e-9, monotonic_now_s=now)
            except PerceptionError as exc:
                self.pending = None
                self.halt()
                self.report(self.machine.update(now, input_healthy=False), now)
                self.get_logger().error(str(exc), throttle_duration_sec=2.0)
                return
            if frame is not None:
                self.latest = self.pending = frame

        def ready_to_drive(self, now):
            if not args.execute_velocity:
                return True
            if self.gate_started is None:
                self.gate_started = now
            if self.gate_future is not None and self.gate_future.done():
                try:
                    if self.gate_future_generation == self.gate_generation:
                        self.gate_ready = self.gate_future.result().success
                except Exception:
                    self.gate_ready = False
                self.gate_future = None
            if not self.gate.service_is_ready():
                self.gate_ready = False
            elif not self.gate_ready and self.gate_future is None:
                self.gate_future_generation = self.gate_generation
                self.gate_future = self.gate.call_async(Trigger.Request())
            if not self.gate_ready and now - self.gate_started > args.gate_timeout:
                raise ValueError('Managed base/drive selector unavailable; restart the updated Jetson 1 launch')
            return self.gate_ready

        def tick(self):
            now = time.monotonic()
            frame, self.pending = self.pending, None
            output = self.machine.update(now, frame)
            if output.state != FollowingState.FOLLOWING:
                self.halt()
            else:
                try:
                    person = next(p for p in self.latest.people if p.track_id == output.target_id
                                  and p.observed and p.confirmed)
                    if self.ready_to_drive(now):
                        self.publish_command(self.controller.update(person.forward_m, person.lateral_m, now))
                    else:
                        self.halt()
                except (ValueError, StopIteration) as exc:
                    self.halt()
                    event = 'navigation_unavailable' if args.execute_velocity and not self.gate_ready else 'input_fault'
                    output = replace(self.machine.disable(), event=event)
                    self.get_logger().error(str(exc))
            self.report(output, now)

        def report(self, output, now):
            if output.event is None and now - self.last_report < 0.5:
                return
            self.last_report = now
            payload = self.bridge.status_payload(output)
            payload.update(backend='velocity', navigation='velocity' if args.execute_velocity else 'preview',
                           navigation_pending=False, linear_mps=self.controller.command.linear_mps,
                           angular_rps=self.controller.command.angular_rps)
            self.status_pub.publish(String(data=json.dumps(payload)))
            self.get_logger().info(f'state={output.state.value} target={output.target_id} event={output.event or "-"}')

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = VelocityFollowing()
    stop_requested = [False]
    def request_stop(_signal, _frame):
        stop_requested[0] = True
    handlers = {s: signal.signal(s, request_stop) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        while rclpy.ok() and not stop_requested[0]:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.stopping = True
        if rclpy.ok():
            node.halt()
            node.report(node.bridge.set_enabled(False), time.monotonic())
            rclpy.spin_once(node, timeout_sec=0.05)
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
