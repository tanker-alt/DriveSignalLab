from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from traffic_demand.runtime.lane_task_runtime import LaneTaskRuntime


class StationaryTaperHoldTests(unittest.TestCase):
    def setUp(self):
        self.actor = Mock(id=7)
        self.log = Mock()
        self.runtime = LaneTaskRuntime(Mock(), None, {}, None, Mock(), 8320, self.log, None)
        self.occupancy = {'road': 900006, 'lanes': [-3, -2]}
        self.record = dict(actor=self.actor, row={'vehicle_id': 'stalled'},
                           frame_waypoint=SimpleNamespace(is_junction=False),
                           last_lane=(900006, -3), last_speed_mps=0.,
                           tm_idle_since_s=0., continuous_stopped_s=83.,
                           lateral_stable=False, sweep_occupancy=self.occupancy)

    def test_hold_at_taper_retains_adjacent_lane_occupancy(self):
        self.runtime.protect_stationary_actor(self.record, 83.)
        self.actor.set_autopilot.assert_called_once_with(False, 8320)
        self.runtime.api.VehicleControl.assert_called_once_with(brake=1.)
        self.actor.apply_control.assert_called_once()
        self.assertIs(self.record['sweep_occupancy'], self.occupancy)
        self.assertEqual(self.runtime.stationary_brake, {7})

    def test_does_not_interrupt_active_lane_change(self):
        self.record['lane_change_request'] = {'started': True}
        self.runtime.protect_stationary_actor(self.record, 83.)
        self.actor.set_autopilot.assert_not_called()
        self.assertIs(self.record['sweep_occupancy'], self.occupancy)
