import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src'))
from traffic_demand.runtime.lane_change_coordinator import intent, has_priority


class CoordinatorTests(unittest.TestCase):
    def rec(self, vid, source, target, t=0):
        r = {'row': {'vehicle_id': vid}}
        r['lane_change_intent'] = intent(r, 7, source, target, t)
        return r

    def test_right_side_wins_reciprocal_conflict(self):
        left = self.rec('left', -2, -1)
        right = self.rec('right', -1, -2)
        active = {'left': left, 'right': right}
        self.assertFalse(has_priority(left, active, left['lane_change_intent'], 1)[0])
        self.assertTrue(has_priority(right, active, right['lane_change_intent'], 1)[0])

    def test_tie_uses_stable_vehicle_id(self):
        a = self.rec('a', 2, 3)
        b = self.rec('b', 3, 2)
        active = {'a': a, 'b': b}
        self.assertTrue(has_priority(a, active, a['lane_change_intent'], 1)[0])
        self.assertFalse(has_priority(b, active, b['lane_change_intent'], 1)[0])

    def test_expired_intent_does_not_block(self):
        a = self.rec('a', -2, -1, 0)
        b = self.rec('b', -1, -2, 0)
        self.assertTrue(has_priority(a, {'a': a, 'b': b}, a['lane_change_intent'], 11)[0])

    def test_candidate_without_a_feasible_gap_cannot_reserve_priority(self):
        left = self.rec('left', -2, -1)
        right = self.rec('right', -1, -2)
        active = {'left': left, 'right': right}
        proposed = dict(left['lane_change_intent'], require_ready_contenders=True)
        self.assertTrue(has_priority(left, active, proposed, 1)[0])
        right['lane_change_ready'] = (7, -1, -2, .9)
        self.assertFalse(has_priority(left, active, proposed, 1)[0])


if __name__ == '__main__':
    unittest.main()
