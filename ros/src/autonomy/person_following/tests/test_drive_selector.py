import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'navigation' / 'navigation_nodes'))
from drive_selector import DriveSelector, ZERO


def follow(request='request-1'):
    return dict(mode='follow', stop=False, request_id=request)


class DriveSelectorTests(unittest.TestCase):
    def setUp(self):
        self.selector = DriveSelector()

    def enable(self):
        self.selector.set_backend('velocity')
        self.selector.mode_command(follow())

    def test_nav2_is_default_and_other_sources_are_ignored(self):
        self.assertEqual(self.selector.velocity('nav2', 0.3, 0.1, 0), (0.3, 0.1))
        self.assertIsNone(self.selector.velocity('velocity', 0.2, 0, 0, 'request-1'))
        self.assertIsNone(self.selector.velocity('manual', 0.2, 0, 0))

    def test_selected_following_excludes_nav2_and_manual(self):
        self.enable()
        self.assertEqual(self.selector.mode, 'following')
        self.assertIsNone(self.selector.velocity('nav2', 0.7, 1, 0))
        self.assertIsNone(self.selector.velocity('manual', 0.7, 1, 0))
        self.assertEqual(self.selector.velocity('velocity', 0.2, 0.1, 0, 'request-1'), (0.2, 0.1))

    def test_switching_to_manual_excludes_following_and_auto_can_resume(self):
        self.enable()
        self.selector.mode_command(dict(mode='manual', stop=False))
        self.assertIsNone(self.selector.velocity('velocity', 0.2, 0, 0, 'request-1'))
        self.assertEqual(self.selector.velocity('manual', -0.1, 0, 0), (-0.1, 0))
        self.selector.mode_command(dict(mode='location', stop=False))
        self.assertEqual(self.selector.velocity('nav2', 0.3, 0, 0), (0.3, 0))

    def test_stop_blocks_every_source_and_duplicate_follow_cannot_restart(self):
        self.enable()
        self.selector.mode_command(dict(mode='stop', stop=True))
        for source in ('nav2', 'manual', 'velocity'):
            self.assertIsNone(self.selector.velocity(source, 0.2, 0, 1, 'request-1'))
        self.selector.mode_command(follow())
        self.assertEqual(self.selector.mode, 'stopped')
        self.selector.mode_command(follow('request-2'))
        self.assertEqual(self.selector.mode, 'following')

    def test_old_session_commands_are_ignored(self):
        self.enable()
        self.selector.mode_command(follow('request-2'))
        self.assertIsNone(self.selector.velocity('velocity', 0.2, 0, 0, 'request-1'))
        self.assertEqual(self.selector.velocity('velocity', 0.2, 0, 0, 'request-2'), (0.2, 0))

    def test_velocity_watchdog_stops_a_dead_or_disconnected_runner(self):
        self.enable()
        self.selector.velocity('velocity', 0.2, 0, 0, 'request-1')
        self.assertIsNone(self.selector.watchdog(0.25))
        self.assertEqual(self.selector.watchdog(0.26), ZERO)
        self.assertIsNone(self.selector.watchdog(0.3))
        self.assertEqual(self.selector.mode, 'stopped')
        self.assertIsNone(self.selector.velocity('velocity', 0.2, 0, 0.3, 'request-1'))
        self.selector.mode_command(follow())
        self.assertEqual(self.selector.mode, 'stopped')

    def test_manual_watchdog_still_works(self):
        self.selector.manual_command('manual')
        self.selector.velocity('manual', 0.2, 0, 0)
        self.assertEqual(self.selector.watchdog(0.51), ZERO)

    def test_following_limits_and_invalid_numbers(self):
        self.enable()
        self.assertEqual(self.selector.velocity('velocity', 5, -9, 0, 'request-1'), (0.2, -0.5))
        self.assertEqual(self.selector.velocity('velocity', -1, 0, 0, 'request-1'), ZERO)
        for value in (math.nan, math.inf, True, None, 'fast', 10**500):
            with self.subTest(value=value):
                self.assertEqual(self.selector.velocity('velocity', value, 0, 0, 'request-1'), ZERO)

    def test_backend_change_does_not_release_a_stop_or_manual_control(self):
        self.selector.mode_command(dict(mode='stop', stop=True))
        self.selector.set_backend('velocity')
        self.assertEqual(self.selector.mode, 'stopped')
        self.selector.manual_command('manual')
        self.selector.set_backend('nav2')
        self.assertEqual(self.selector.mode, 'manual')

    def test_navigation_cancel_invalidates_session(self):
        self.enable()
        self.selector.suspend()
        self.assertIsNone(self.selector.velocity('velocity', 0.2, 0, 0, 'request-1'))
        self.selector.mode_command(follow())
        self.assertEqual(self.selector.mode, 'stopped')

    def test_bad_mode_or_backend_is_rejected(self):
        for payload in ([], {}, dict(mode='follow', stop='false'), dict(mode='follow', stop=False)):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                self.selector.mode_command(payload)
        with self.assertRaises(ValueError):
            self.selector.set_backend('both')
