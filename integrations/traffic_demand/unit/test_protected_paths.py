import unittest

from traffic_demand.runtime.protected_paths import same_direction_adjacent_ring_lane


class RingLaneSafetyTests(unittest.TestCase):
    def test_same_direction_adjacent_ring_lanes_are_checked_together(self):
        rings = {40020, 40021, 40022, 40023}
        self.assertTrue(same_direction_adjacent_ring_lane((40023, -2), (40023, -1), rings))

    def test_different_direction_or_non_adjacent_lanes_are_not_grouped(self):
        rings = {40020, 40021, 40022, 40023}
        self.assertFalse(same_direction_adjacent_ring_lane((40023, -2), (40023, 1), rings))
        self.assertFalse(same_direction_adjacent_ring_lane((40023, -3), (40023, -1), rings))
        self.assertFalse(same_direction_adjacent_ring_lane((40004, -2), (40004, -1), rings))
