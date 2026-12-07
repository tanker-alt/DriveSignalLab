from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

try:
    import carla
except ImportError:
    carla = None

from traffic_demand.runtime.dynamic_recovery import RecoveryPlanner
from traffic_demand.runtime.forward_safety import forward_limit
from traffic_demand.runtime.lane_task_runtime import LaneTaskRuntime
from traffic_demand.runtime.protected_paths import ProtectedPaths
from traffic_demand.runtime.ring_conflict_guard import RingConflictGuard


def sample(vehicle_id, x, y, speed, lane):
    location = carla.Location(x=x, y=y)
    return dict(row={'vehicle_id': vehicle_id}, last_lane=lane,
                bounding_box=carla.BoundingBox(carla.Location(), carla.Vector3D(2.4, .9, .8)),
                frame_sample=dict(location=location, transform=carla.Transform(location),
                                  velocity=carla.Vector3D(x=speed)))


@unittest.skipIf(carla is None, 'CARLA value types unavailable')
class ForwardSafetyTests(unittest.TestCase):
    def test_stopped_leader_across_connector_projection_still_brakes_follower(self):
        rear = sample('691', 0, 0, 6.44, (40100, -1))
        lead = sample('548', 5.18, .25, 0, (40102, -1))
        frame = NS(max_length=2.4, neighbors=lambda record, radius: [rear, lead])
        cap, blocker, gap, hard = forward_limit(rear, frame)
        self.assertEqual(blocker, '548')
        self.assertLess(gap, .5)
        self.assertAlmostEqual(cap, 0.)
        self.assertTrue(hard)
        lead['frame_sample']['location'].y = 3.5
        self.assertIsNone(forward_limit(rear, frame))

    def test_projection_jump_preserves_existing_ring_hold_until_a_valid_grant(self):
        guard = RingConflictGuard([], None)
        key = (40133,-1)
        guard.movements[key] = dict(source=40022, source_lane=-1, target=40004, target_lane=1,
                                    circulating=True)
        guard.conflicts[key] = set()
        guard.room_in_target = lambda _: {}
        guard.held = {865:461}
        guard.held_movements = {865:key}
        record = sample('865',0,0,10,(40022,-2))
        record['signal_wait'] = None
        guard.update({865:record}, 1606.45, Mock())
        self.assertEqual(guard.held, {865:461})
        record['last_lane'] = (40022,-1)
        record['last_speed_mps'] = 2.
        record['progress'] = NS(stage_index=0, stages=[{}, {'first':0}],
                                points=[dict(road_id=40133, lane_id=-1)])
        record['signal_wait'] = dict(front_to_stop_m=-2., state='Green')
        guard.update({865:record}, 1607.6, Mock())
        self.assertEqual(guard.admitted, {865:key})
        self.assertFalse(guard.held)

    def test_stationary_protection_defers_handoff_inside_a_connector(self):
        actor = Mock(id=963, is_alive=True)
        record = dict(actor=actor, row={'vehicle_id':'963'}, frame_waypoint=NS(is_junction=True))
        runtime = LaneTaskRuntime(Mock(), None, {963:record}, None, carla, 8000, Mock(), None)
        runtime.protected = NS()
        runtime.stationary_brake.add(963)
        runtime.restore_stationary_actors(1042.2)
        actor.set_autopilot.assert_not_called()
        self.assertTrue(record['forward_handoff'])

    def test_first_reverse_command_after_handoff_reacquires_and_brakes(self):
        actor = Mock(id=963)
        actor.get_control.return_value = carla.VehicleControl(throttle=.5, reverse=True)
        record = sample('963', 522.55, -494.75, 0, (40003,2))
        record.update(actor=actor, progress=NS(stage_index=-1), last_speed_mps=0., tm_handoff_until=1043.2)
        runtime = NS(api=carla, signals=NS(stops={}, plan=None), drivers={}, tm_port=8480,
                     log=Mock(), controller_class=Mock())
        protected = ProtectedPaths(runtime, dict(junctions=[]))
        protected.advance(1042.25, None, {963:record})
        actor.set_autopilot.assert_called_once_with(False,8480)
        control = actor.apply_control.call_args[0][0]
        self.assertEqual(control.brake,1.)
        self.assertFalse(control.reverse)
        self.assertEqual(record['protected_path'],'forward')

    def test_reverse_recovery_requires_forward_motion_before_release(self):
        actor = Mock(id=963)
        actor.get_speed_limit.return_value = 30.
        actor.get_control.return_value = carla.VehicleControl(reverse=True)
        record = sample('963', 3., 0., 0., (40003,-1))
        transform = record['frame_sample']['transform']
        record.update(actor=actor, progress=NS(stage_index=-1, index=0,
                      points=[dict(x=x, y=0., z=0.) for x in range(3, 12)]),
                      last_speed_mps=0., tm_handoff_until=1043.2,
                      frame_waypoint=NS(is_junction=False, lane_width=3.5, transform=transform))
        runtime = NS(api=carla, signals=NS(stops={}, plan=None), drivers={}, tm_port=8480,
                     log=Mock(), controller_class=Mock(), restore_tm=Mock())
        protected = ProtectedPaths(runtime, dict(junctions=[]))
        frame = NS(neighbors=lambda record, radius: [record])
        protected.advance(1042.25, frame, {963:record})
        protected.advance(1042.30, frame, {963:record})
        runtime.restore_tm.assert_not_called()
        record['frame_sample']['velocity'] = carla.Vector3D(x=.6)
        protected.advance(1042.35, frame, {963:record})
        protected.advance(1042.90, frame, {963:record})
        runtime.restore_tm.assert_called_once_with(record, 1042.90)

    def test_actual_backing_triggers_without_reverse_gear(self):
        record = sample('963', 3., 0., -.5, (40003,-1))
        actor = Mock(id=963)
        actor.get_control.return_value = carla.VehicleControl(reverse=False)
        record.update(actor=actor, progress=NS(stage_index=-1), last_speed_mps=.5, tm_handoff_until=10.)
        runtime = NS(api=carla, signals=NS(stops={}, plan=None), drivers={}, tm_port=8480,
                     log=Mock(), controller_class=Mock())
        protected = ProtectedPaths(runtime, dict(junctions=[]))
        protected.advance(1., None, {963:record})
        self.assertEqual(actor.apply_control.call_args[0][0].brake, 1.)

    def test_invalid_route_still_gets_stationary_protection(self):
        actor = Mock(id=963, is_alive=True)
        record = dict(actor=actor, row={'vehicle_id':'963'}, frame_waypoint=NS(is_junction=False),
                      frame_invalid=True, tm_idle_since_s=0., last_speed_mps=0.,
                      continuous_stopped_s=82., last_lane=(900010,-3))
        runtime = LaneTaskRuntime(Mock(), None, {963:record}, None, carla, 8000, Mock(), None)
        runtime.protect_stationary_actor(record, 82.)
        self.assertEqual(runtime.stationary_brake, {963})
        self.assertEqual(actor.apply_control.call_args[0][0].brake, 1.)

    def test_boundary_mismatch_uses_driving_end_and_preserves_verified_exit(self):
        lane = (70004,0,2)
        graph = NS(segments={lane:(NS(s=160.,is_junction=True),NS(s=.01))},
                   exits={lane}, edges={lane:set()})
        planner = RecoveryPlanner(graph)
        waypoint = NS(road_id=70004, section_id=0, lane_id=2, is_junction=False, s=49.)
        monitor = NS(expected=[(60004,3)], violation=None)
        self.assertAlmostEqual(planner.unverified_boundary_room(waypoint, monitor),48.99)
        monitor.expected = [(70004,2)]
        self.assertIsNone(planner.unverified_boundary_room(waypoint, monitor))
