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
        self.guard.room_in_target = lambda active: {}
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

    def test_only_queue_head_can_request_a_connector(self):
        del self.active[1]
        head = self.active[2]
        head['signal_wait']['front_to_stop_m'] = -4
        follower = dict(head, row={'vehicle_id': 'follower'}, last_speed_mps=15,
                        signal_wait={'front_to_stop_m': -8, 'state': 'Green'})
        self.active[3] = follower
        self.guard.admitted = {3: self.east}
        self.guard.update(self.active, 4., self.log)
        self.assertEqual(self.guard.admitted, {2: self.east})

    def test_nonconflicting_movement_still_needs_receiving_space(self):
        del self.active[1]
        self.guard.conflicts[self.east] = set()
        self.active[3] = dict(last_lane=(40021, -1), row={'vehicle_id': 'downstream'},
                              signal_wait=None)
        self.guard.approach = lambda record: self.east if record.get('signal_wait') else None
        self.guard.room_in_target = lambda active: {(40021, -1): (2., 3)}
        self.guard.update(self.active, 4., self.log)
        self.assertEqual(self.guard.held, {2: 3})
        self.assertFalse(self.guard.admitted)

    def test_external_entry_preserves_last_circulating_receiving_space(self):
        del self.active[1]
        self.guard.ring_roads = {40020: 'ring', 40021: 'ring'}
        self.guard.room_in_target = lambda active: {(40020, -1): (2., None)}
        self.guard.update(self.active, 4., self.log)
        self.assertEqual(self.guard.held, {2: None})

        self.guard.movements[self.east]['circulating'] = True
        self.guard.update(self.active, 4.05, self.log)
        self.assertEqual(self.guard.admitted, {2: self.east})
