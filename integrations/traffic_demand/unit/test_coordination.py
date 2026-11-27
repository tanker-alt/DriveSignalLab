import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))

from traffic_demand.runtime.coordination import Coordinator, MovementGate, Reservation


class CoordinationTests(unittest.TestCase):
    def test_reservation_lifecycle_and_no_duplicate_request(self):
        c = Coordinator('tm_with_safety')
        first = c.request_lane_change('v1', 1, -1, -2, 0)
        self.assertEqual(first.state, 'requested')
        self.assertIs(first, c.request_lane_change('v1', 1, -1, -2, 1))
        c.advance('v1', 1, observed_lane=-1, permitted=True)
        self.assertEqual(first.state, 'executing')
        c.advance('v1', 2, observed_lane=-2, target_lane=-2)
        self.assertEqual(first.state, 'completed')

    def test_expired_reservation_aborts(self):
        r = Reservation('v', 1, -1, -2, 0, duration_s=1)
        self.assertTrue(r.expired(1))
        r.transition('aborted', 1, 'expired')
        self.assertEqual(r.state, 'aborted')

    def test_gate_and_recovery_modes(self):
        gate = MovementGate({'m1': {'m2'}}, queue_limit=2)
        self.assertEqual(gate.decide('m1', signal='Red'), 'deny')
        self.assertEqual(gate.decide('m1', conflict_active={'m2'}), 'deny')
        self.assertEqual(gate.decide('m1', queue=2), 'slow')
        c = Coordinator('tm_with_recovery')
        c.observe(0, {'v': {'speed_mps': 0}}, {})
        result = c.observe(31, {'v': {'speed_mps': 0}}, {})
        self.assertTrue(result['deadlocked'])


if __name__ == '__main__':
    unittest.main()
