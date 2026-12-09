import math
import unittest

from velocity_controller import VelocityCommand, VelocityConfig, VelocityController


class VelocityControllerTests(unittest.TestCase):
    def moving(self, point=(2.0, 0.0)):
        controller = VelocityController()
        for i in range(21):
            controller.update(*point, i * 0.05)
        return controller

    def test_default_distance_and_hold_band(self):
        for point in ((0.4, 0), (0.45, 0), (0.24, 0.32)):
            with self.subTest(point=point):
                controller = self.moving()
                self.assertEqual(controller.update(*point, 1.05), VelocityCommand())

    def test_forward_speed_is_bounded_and_reduces_on_approach(self):
        controller = self.moving()
        self.assertAlmostEqual(controller.command.linear_mps, 0.2)
        near = controller.update(0.5, 0, 1.05)
        self.assertGreater(near.linear_mps, 0)
        self.assertLess(near.linear_mps, 0.2)
        self.assertEqual(near.angular_rps, 0)

    def test_left_right_steering_and_large_bearing_turn_in_place(self):
        for lateral in (-2.0, 2.0):
            with self.subTest(lateral=lateral):
                command = self.moving((1, lateral)).command
                self.assertEqual(command.linear_mps, 0)
                self.assertAlmostEqual(abs(command.angular_rps), 0.5)
                self.assertGreater(command.angular_rps * lateral, 0)

    def test_uses_radial_distance(self):
        command = self.moving((0.44, 0.1)).command
        self.assertGreater(command.linear_mps, 0)  # forward depth alone is inside the hold band

    def test_startup_acceleration_is_limited_even_after_long_tick_gap(self):
        controller = VelocityController()
        self.assertEqual(controller.update(2, 0, 0), VelocityCommand())
        self.assertAlmostEqual(controller.update(2, 0, 0.05).linear_mps, 0.02)
        self.assertAlmostEqual(controller.update(2, 0, 5).linear_mps, 0.06)

    def test_stop_clears_history_and_reacquisition_starts_from_zero(self):
        controller = self.moving()
        self.assertEqual(controller.stop(), VelocityCommand())
        self.assertEqual(controller.update(2, 0, 2), VelocityCommand())

    def test_invalid_measurement_or_clock_stops(self):
        for point, stamp in (((0, 0), 2), ((-1, 0), 2), ((math.nan, 0), 2),
                             ((2, math.inf), 2), ((2, 0), math.inf), ((2, 0), 0.5)):
            with self.subTest(point=point, stamp=stamp):
                controller = self.moving()
                with self.assertRaises(ValueError):
                    controller.update(*point, stamp)
                self.assertEqual(controller.command, VelocityCommand())

    def test_invalid_config(self):
        for values in ({'distance_m': 0}, {'tolerance_m': 0.4}, {'max_linear_mps': math.nan},
                       {'turn_in_place_rad': math.pi / 2}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                VelocityConfig(**values)
