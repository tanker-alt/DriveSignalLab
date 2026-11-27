from types import SimpleNamespace
import unittest

from traffic_demand.runtime.ring_conflict_guard import RingConflictGuard


class StopLineReservationTests(unittest.TestCase):
    def setUp(self):
        self.guard = RingConflictGuard([], None)
        self.west = (40100, -2)
        self.east = (40103, -1)
        self.source = (40003, 2)
        self.guard.movements = {
            self.west: dict(source=40020, target=40021, target_lane=-2, circulating=True),
            self.east: dict(source=40003, target=40021, target_lane=-1, circulating=False),
        }
        self.guard.conflicts = {self.west: {self.east}, self.east: {self.west}}
        self.guard.approach = lambda record: self.east
        self.guard.room_in_target = lambda active: ({}, {})
        self.guard.committed = {1: self.west}
        self.log = SimpleNamespace(event=lambda *args, **options: None)
        self.active = {
            1: dict(last_lane=self.west),
            2: dict(last_lane=self.source, last_speed_mps=.07,
                    row={'vehicle_id': 'entrant'},
                    bounding_box=SimpleNamespace(extent=SimpleNamespace(x=2.4)),
                    signal_wait={'front_to_stop_m': .01, 'state': 'Green'}),
        }

    def test_crossed_bumper_does_not_override_conflicting_reservation(self):
        self.guard.held = {2: 1}
        self.guard.update(self.active, 4., self.log)
        self.assertEqual(self.guard.held, {2: 1})
        self.assertNotIn(2, self.guard.committed)

    def test_entrant_must_receive_grant_before_preemptive_commit(self):
        del self.active[1]
        self.guard.update(self.active, 4., self.log)
        self.assertEqual(self.guard.admitted, {2: self.east})
        self.assertNotIn(2, self.guard.committed)
        self.guard.update(self.active, 4.05, self.log)
        self.assertEqual(self.guard.committed, {2: self.east})

    def test_red_keeps_unauthorized_overrun_held(self):
        del self.active[1]
        self.active[2]['signal_wait']['state'] = 'Red'
        self.guard.update(self.active, 4., self.log)
        self.assertIn(2, self.guard.held)
        self.assertFalse(self.guard.admitted)

    def test_vehicle_already_on_connector_remains_committed(self):
        self.active[2]['last_lane'] = self.east
        self.guard.update(self.active, 4., self.log)
        self.assertEqual(self.guard.committed, {1: self.west, 2: self.east})
