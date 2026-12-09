"""Run real ROS-node callbacks with deterministic clocks and fake transports.

This checks integration logic, not DDS, driver remapping or physical motion.
"""

import ast
from concurrent.futures import Future
from dataclasses import replace
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

from mode_bridge import FollowingModeBridge, ModeCommandError
from perception_adapter import COORDINATE_CONVENTION, PerceptionAdapter, PerceptionError
from state_machine import FollowingConfig, FollowingState, FollowingStateMachine
from velocity_controller import VelocityConfig, VelocityController

NAV = Path(__file__).resolve().parents[2] / 'navigation' / 'navigation_nodes'
sys.path.insert(0, str(NAV))
from drive_selector import DriveSelector


class Twist:
    def __init__(self):
        self.linear = NS(x=0.0, y=0.0, z=0.0)
        self.angular = NS(x=0.0, y=0.0, z=0.0)


def build_node(path, class_name, execute=True):
    clock = [0.0]
    class Publisher:
        def __init__(self):
            self.messages = []
            self.subscribers = 1
        def publish(self, msg):
            self.messages.append(msg)
        def get_subscription_count(self):
            return self.subscribers
    class Client:
        connected = True
        success = True
        def service_is_ready(self):
            return self.connected
        def call_async(self, request):
            future = Future()
            future.set_result(NS(success=self.success))
            return future
    class Node:
        def __init__(self, _name):
            self.publishers = {}
        def create_publisher(self, _kind, topic, _qos):
            self.publishers[topic] = Publisher()
            return self.publishers[topic]
        def create_client(self, *_args):
            return Client()
        def create_subscription(self, *_args):
            pass
        def create_service(self, *_args):
            pass
        def create_timer(self, *_args, **_kwargs):
            pass
        def get_clock(self):
            return NS(now=lambda: NS(nanoseconds=round((1000 + clock[0]) * 1e9)))
        def get_logger(self):
            return NS(info=lambda *a, **kw: None, error=lambda *a, **kw: None,
                      warning=lambda *a, **kw: None)
        def declare_parameter(self, _name, value):
            return NS(value=value)
    tree = ast.parse(path.read_text())
    classes = [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == class_name]
    assert len(classes) == 1
    scope = dict(Node=Node, Twist=Twist, String=NS, SetBool=NS(Request=NS), Trigger=NS(Request=NS),
                 CancelGoal=NS(Request=NS), QoSProfile=lambda **kw: NS(**kw),
                 DurabilityPolicy=NS(TRANSIENT_LOCAL=1), ReliabilityPolicy=NS(BEST_EFFORT=1),
                 Clock=lambda **kw: NS(**kw), ClockType=NS(STEADY_TIME=1),
                 time=NS(monotonic=lambda: clock[0]), json=json, replace=replace,
                 FollowingConfig=FollowingConfig, FollowingState=FollowingState,
                 FollowingStateMachine=FollowingStateMachine, FollowingModeBridge=FollowingModeBridge,
                 ModeCommandError=ModeCommandError, PerceptionAdapter=PerceptionAdapter,
                 PerceptionError=PerceptionError, VelocityController=VelocityController,
                 DriveSelector=DriveSelector, tracking=FollowingConfig(input_timeout_s=1.0), velocity=VelocityConfig(),
                 args=NS(execute_velocity=execute, topic='/social_perception/tracks', mode_topic='/middleman/mode',
                         status_topic='/person_following/status', input_timeout=1.0, control_hz=20, gate_timeout=2.0))
    exec(compile(ast.Module(body=classes, type_ignores=[]), str(path), 'exec'), scope)
    return scope[class_name](), clock


class VelocityRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.path = Path(__file__).resolve().parents[1] / 'ros_velocity_follow.py'
        self.node, self.clock = build_node(self.path, 'VelocityFollowing')

    def mode(self, mode='follow', request='request-1', stop=False):
        self.node.on_mode(NS(data=json.dumps(dict(mode=mode, target='', intent='', stop=stop, request_id=request))))

    def observe(self, stamp, people=None):
        self.clock[0] = stamp
        if people is None:
            people = [dict(id=7, x=2.0, y=0.0, age_since_seen_s=0.0, observed=True, confirmed=True)]
        self.node.on_tracks(NS(data=json.dumps(dict(stamp_sec=1000 + stamp,
            coordinate_convention=COORDINATE_CONVENTION, tracks=people))))
        self.node.tick()

    def start(self):
        self.mode()
        for stamp in (0, 0.05, 0.1, 0.15):
            self.observe(stamp)

    def last_command(self):
        return json.loads(self.node.drive_pub.messages[-1].data)

    def test_execution_uses_gate_and_session_id_without_direct_base_publisher(self):
        self.start()
        command = self.last_command()
        self.assertEqual(command['request_id'], 'request-1')
        self.assertGreater(command['linear_mps'], 0)
        self.assertNotIn('/cmd_vel', self.node.publishers)
        self.assertNotIn('/cmd_vel_selected', self.node.publishers)
        self.assertNotIn('/person_following/goal_preview', self.node.publishers)

    def test_preview_computes_velocities_without_actuation(self):
        self.node, self.clock = build_node(self.path, 'VelocityFollowing', execute=False)
        self.start()
        self.assertGreater(self.node.preview_pub.messages[-1].linear.x, 0)
        self.assertEqual(self.node.drive_pub.messages, [])

    def test_missing_person_stops_immediately_and_same_id_reacquires(self):
        self.start()
        self.observe(0.2, [])
        self.assertEqual(self.node.machine.state, FollowingState.TEMPORARILY_LOST)
        self.assertEqual(self.last_command()['linear_mps'], 0)
        self.observe(0.4)
        self.assertEqual(self.node.machine.target_id, 7)
        self.assertEqual(self.last_command()['linear_mps'], 0)  # ramp restarts
        self.observe(0.45)
        self.assertGreater(self.last_command()['linear_mps'], 0)

    def test_hold_stops_both_velocities(self):
        self.start()
        person = dict(id=7, x=0.4, y=0.0, age_since_seen_s=0.0, observed=True, confirmed=True)
        self.observe(0.2, [person])
        self.assertEqual(self.last_command()['linear_mps'], 0)
        self.assertEqual(self.last_command()['angular_rps'], 0)

    def test_stop_and_different_mode_send_zero_and_disable(self):
        for mode in ('stop', 'manual', 'location'):
            with self.subTest(mode=mode):
                self.setUp()
                self.start()
                self.mode(mode=mode, request='request-2', stop=mode == 'stop')
                self.assertEqual(self.node.machine.state, FollowingState.IDLE)
                self.assertEqual(self.last_command()['linear_mps'], 0)

    def test_stale_or_malformed_tracks_end_session(self):
        for fault in ('stale', 'invalid'):
            with self.subTest(fault=fault):
                self.setUp()
                self.start()
                if fault == 'stale':
                    self.clock[0] = 1.2
                    self.node.tick()
                else:
                    self.node.on_tracks(NS(data='not JSON'))
                self.assertEqual(self.node.machine.state, FollowingState.IDLE)
                self.assertEqual(self.last_command()['linear_mps'], 0)

    def test_loss_timeout_does_not_select_another_person_or_restart(self):
        self.start()
        other = dict(id=8, x=0.6, y=0.0, age_since_seen_s=0.0, observed=True, confirmed=True)
        for stamp in (0.4, 0.8, 1.2, 1.6, 2.0, 2.16):
            self.observe(stamp, [other])
        status = json.loads(self.node.status_pub.messages[-1].data)
        self.assertEqual(status['event'], 'target_lost')
        self.assertEqual(status['request_id'], 'request-1')
        self.observe(2.2, [other])
        self.assertEqual(self.node.machine.state, FollowingState.IDLE)

    def test_execution_refuses_unmanaged_base(self):
        self.node.gate.connected = False
        self.mode()
        for stamp in (0, 0.5, 1.0, 1.5, 2.1):
            self.observe(stamp)
        self.assertEqual(self.node.machine.state, FollowingState.IDLE)
        self.assertTrue(all(json.loads(m.data)['linear_mps'] == 0 for m in self.node.drive_pub.messages))
        self.assertEqual(json.loads(self.node.status_pub.messages[-1].data)['event'], 'navigation_unavailable')

    def test_manual_enable_cannot_restart_an_ended_voice_session(self):
        self.start()
        self.node.on_enable(NS(data=False), NS())
        response = self.node.on_enable(NS(data=True), NS())
        self.assertFalse(response.success)
        self.assertEqual(self.node.machine.state, FollowingState.IDLE)

    def test_navigation_cancel_sends_zero_and_reports_disabled(self):
        self.start()
        self.node.on_cancel(NS())
        self.assertEqual(self.node.machine.state, FollowingState.IDLE)
        self.assertEqual(self.last_command()['linear_mps'], 0)
        status = json.loads(self.node.status_pub.messages[-1].data)
        self.assertEqual((status['event'], status['request_id']), ('disabled', 'request-1'))

    def test_late_gate_response_from_previous_session_cannot_enable_a_new_one(self):
        pending = []
        def request(_msg):
            future = Future()
            pending.append(future)
            return future
        self.node.gate.call_async = request
        self.mode()
        self.observe(0)
        self.mode(request='request-2')
        pending[0].set_result(NS(success=True))
        self.observe(0.1)
        self.assertFalse(self.node.gate_ready)
        self.assertEqual(self.last_command()['linear_mps'], 0)
        self.assertEqual(len(pending), 2)
        pending[1].set_result(NS(success=True))
        self.observe(0.15)
        self.observe(0.2)
        self.assertGreater(self.last_command()['linear_mps'], 0)
        self.assertEqual(self.last_command()['request_id'], 'request-2')


class DriveManagerRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.node, self.clock = build_node(NAV / 'mode_manager.py', 'ModeManager')
        self.node.on_backend(NS(data='velocity'))
        self.node.on_middleman_mode(NS(data=json.dumps(dict(mode='follow', stop=False, request_id='request-1'))))

    def send(self):
        self.node.on_following(NS(data=json.dumps(dict(request_id='request-1', linear_mps=0.2, angular_rps=0.1))))

    def test_only_selected_source_reaches_managed_base(self):
        self.send()
        self.assertEqual(self.node.cmd_pub.messages[-1].linear.x, 0.2)
        count = len(self.node.cmd_pub.messages)
        msg = Twist()
        msg.linear.x = 0.7
        self.node.on_nav2(msg)
        self.node.on_teleop(msg)
        self.assertEqual(len(self.node.cmd_pub.messages), count)
        self.assertIn('/cmd_vel_selected', self.node.publishers)
        self.assertNotIn('/cmd_vel', self.node.publishers)

    def test_nav2_backend_and_manual_mode_keep_their_own_outputs(self):
        self.node.on_backend(NS(data='nav2'))
        msg = Twist()
        msg.linear.x = 0.3
        self.node.on_nav2(msg)
        self.assertEqual(self.node.cmd_pub.messages[-1].linear.x, 0.3)
        self.node.on_middleman_mode(NS(data=json.dumps(dict(mode='manual', stop=False))))
        self.node.on_teleop(msg)
        self.assertEqual(self.node.cmd_pub.messages[-1].linear.x, 0.3)
        count = len(self.node.cmd_pub.messages)
        self.node.on_nav2(msg)
        self.assertEqual(len(self.node.cmd_pub.messages), count)

    def test_dead_runner_watchdog_reports_correlated_failure_and_blocks_late_packet(self):
        self.send()
        self.clock[0] = 0.3
        self.node.watchdog()
        self.assertEqual(self.node.cmd_pub.messages[-1].linear.x, 0)
        status = json.loads(self.node.following_status_pub.messages[-1].data)
        self.assertEqual((status['request_id'], status['event']), ('request-1', 'input_stale'))
        count = len(self.node.cmd_pub.messages)
        self.send()
        self.assertEqual(len(self.node.cmd_pub.messages), count)

    def test_gate_ready_requires_a_subscriber_on_the_managed_base_topic(self):
        self.node.cmd_pub.subscribers = 0
        self.assertFalse(self.node.on_ready(NS(), NS()).success)
        self.node.cmd_pub.subscribers = 1
        self.assertTrue(self.node.on_ready(NS(), NS()).success)
