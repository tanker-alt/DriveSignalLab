import math
import unittest

from traffic_demand.runtime.protected_paths import tee_curve_speed_cap


class TeeCurveSpeedTests(unittest.TestCase):
    def test_straight_remains_at_requested_speed(self):
        path = [dict(x=i, y=0.) for i in range(24)]
        self.assertTrue(math.isinf(tee_curve_speed_cap(path)))

    def test_constant_radius_limits_lateral_acceleration(self):
        radius = 10.
        path = [dict(x=radius * math.sin(i / radius), y=radius * (1 - math.cos(i / radius)))
                for i in range(24)]
        self.assertAlmostEqual(tee_curve_speed_cap(path), 5.)
