import copy
import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src'))
from traffic_demand.runtime.semantic_progress import SemanticProgress, validate_completion


def fixture():
    return [dict(x=x, y=0 if x < 10 else 3.5, z=0, yaw=0,
                 road_id=1 if x < 20 else 101 if x < 30 else 2,
                 lane_id=-1 if x < 10 else -2) for x in range(81)]


class SemanticTests(unittest.TestCase):
    def monitor(self):
        return SemanticProgress(fixture(), 5, {101: 10})

    def replay(self, change_at):
        m = self.monitor()
        hit = False
        for x in range(77):
            lane = -1 if x < change_at else -2
            # A connector overlapping another connector in the same junction
            # must not require exact OpenDRIVE connector projection identity.
            road = 1 if x < 20 else 109 if x < 30 else 2
            crossed, invalid = m.update(x, 0 if x < change_at else 3.5, 0, (road, lane),
                                        projected_junction=10 if 20 <= x < 30 else None)
            self.assertFalse(invalid)
            hit |= crossed
        self.assertTrue(hit)
        validate_completion(m.evidence(), self.monitor())
        return m

    def test_early_and_late_lane_change_can_complete(self):
        for station in (3, 10, 18):
            self.replay(station)

    def test_lateral_departure_from_spline_is_not_road_departure(self):
        m = self.monitor()
        for x in range(18):
            self.assertEqual(m.update(x, -2, 0, (1, -1)), (False, False))
        self.assertGreater(m.max_error_m, 3.5)

    def test_missing_lane_change_can_defer_to_exit_road(self):
        m = self.monitor()
        for x in range(20):
            m.update(x, 0, 0, (1, -1))
        for x in range(20, 31):
            crossed, invalid = m.update(x, 3.5, 0, (101, -2), projected_junction=10)
        self.assertFalse(crossed)
        self.assertFalse(invalid)
        self.assertIsNone(m.violation)

    def test_wrong_junction_and_offroad_are_not_ignored(self):
        for kwargs in (dict(projected_junction=99), dict(driving_area=False)):
            m = self.monitor()
            for x in range(12):
                crossed, invalid = m.update(x, 0, 0, (1, -1), **kwargs)
            self.assertTrue(invalid)
            self.assertFalse(crossed)

    def test_illegal_change_and_teleport_poison_completion(self):
        for kwargs, x in ((dict(lane_change_allowed=False), 1), ({}, 76)):
            m = self.monitor()
            m.update(0, 0, 0, (1, -1))
            crossed, invalid = m.update(x, 3.5, 0, (1, -2), **kwargs)
            self.assertTrue(invalid)
            self.assertFalse(crossed)

    def test_wrong_exit_never_completes(self):
        m = self.monitor()
        for x in range(77):
            road = 1 if x < 20 else 101 if x < 30 else 3
            crossed, _ = m.update(x, 0 if x < 10 else 3.5, 0, (road, -1 if x < 10 else -2),
                                  projected_junction=10 if 20 <= x < 30 else None)
            self.assertFalse(crossed)

    def test_exit_lane_reached_after_plane_can_complete(self):
        m = self.monitor()
        for x in range(77):
            road = 1 if x < 20 else 101 if x < 30 else 2
            lane = -1 if x < 10 or x >= 74 else -2
            m.update(x, 0 if lane == -1 else 3.5, 0, (road, lane),
                     projected_junction=10 if 20 <= x < 30 else None)
        self.assertFalse(m.exit_confirmed)
        self.assertEqual(m.update(77, 3.5, 0, (2, -2)), (True, False))
        self.assertEqual(m.update(78, 3.5, 0, (2, -2)), (False, False))
        validate_completion(m.evidence(), self.monitor())

    def test_audit_rejects_missing_or_forged_obligations(self):
        good = self.replay(18).evidence()
        for field, value in [('observed_stages', []), ('lane_obligation_counts', [2, 0, 0]),
                             ('exit_confirmed', False), ('semantic_violation', 'offroad')]:
            bad = copy.deepcopy(good)
            bad[field] = value
            with self.assertRaises(ValueError):
                validate_completion(bad, self.monitor())

    def test_revisited_junction_requires_second_visit(self):
        points = fixture()
        for p in points[40:50]:
            p['road_id'] = 101
        m = SemanticProgress(points, 5, {101: 10})
        for x in range(77):
            road = 1 if x < 20 else 101 if 20 <= x < 30 or 40 <= x < 50 else 2
            crossed, invalid = m.update(x, 0 if x < 10 else 3.5, 0, (road, -1 if x < 10 else -2),
                                       projected_junction=10 if road == 101 else None)
            self.assertFalse(invalid)
        self.assertTrue(m.exit_confirmed)
        self.assertEqual(m.observed_stages.count(['junction', 10]), 2)


if __name__ == '__main__':
    unittest.main()
