import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src'))
from traffic_demand.runtime.planned_lane_change import (
    guard_sweeps, prepare_intents, release_guards, request_change, request_lane_changes, set_speed,
)
from traffic_demand.runtime.driving_area import driving_sample


class Position:
    def __init__(self, x=0, y=0, z=0):
        self.x, self.y, self.z = x, y, z

    def distance(self, other):
        return ((self.x-other.x)**2+(self.y-other.y)**2+(self.z-other.z)**2)**.5


def waypoint(lane=-2, y=0):
    return NS(road_id=1, lane_id=lane, is_junction=False, lane_width=3.5, lane_type=1,
              lane_change=3, s=20, transform=NS(location=Position(20, y), rotation=NS(yaw=0),
              get_forward_vector=lambda: Position(1)), get_left_lane=lambda: None, get_right_lane=lambda: None)


def actor(x=20, y=0, speed=0):
    return NS(is_alive=True, get_location=lambda: Position(x, y), get_velocity=lambda: Position(speed),
              get_transform=lambda: NS(rotation=NS(yaw=0)), bounding_box=NS(extent=NS(x=2, y=1)))


class ChangeTests(unittest.TestCase):
    def test_batch_priority_uses_both_gap_checks_before_either_request(self):
        for order in (('first', 'preferred'), ('preferred', 'first')):
            with self.subTest(order=order):
                left = waypoint(-2)
                right = waypoint(-1, 3.5)
                right.s = right.transform.location.x = 32
                aligned_left = waypoint(-2)
                aligned_left.s = aligned_left.transform.location.x = 32
                left.get_left_lane = lambda: waypoint(-1, 3.5)
                right.get_right_lane = lambda: aligned_left
                records = {}
                for name, wp, target, priority in (
                    ('first', left, -1, 2),
                    ('preferred', right, -2, 1),
                ):
                    records[name] = dict(
                        actor=actor(wp.s, wp.transform.location.y), row={'vehicle_id':name},
                        frame_waypoint=wp, lane_task_rank=(priority, name),
                        progress=NS(stage_index=0, lane_obligations=[0],
                                    stages=[dict(key=('road', 1), lanes=[target], last=0)],
                                    points=[dict(s=100)]),
                    )
                active = {name:records[name] for name in order}
                tm, log = Mock(), Mock()
                api = NS(LaneType=NS(Driving=1), LaneChange=NS(Left=1, Right=2))
                prepare_intents(active, 100.)
                request_lane_changes(active.values(), active, tm, 100., 30., log, api, 15)
                tm.force_lane_change.assert_called_once_with(records['preferred']['actor'], True)
                self.assertEqual(records['first']['lane_change_blocker'], 'preferred')

    def setup_case(self):
        wp = waypoint()
        wp.get_left_lane = lambda: waypoint(-1, 3.5)
        monitor = NS(stage_index=0, stages=[dict(key=('road', 1), lanes=[-2, -1], last=0)],
                     lane_obligations=[1], points=[dict(s=100)])
        record = dict(progress=monitor, actor=actor(), row=dict(vehicle_id='v'))
        api = NS(LaneType=NS(Driving=1), LaneChange=NS(Left=1, Right=2))
        return wp, record, api

    def test_map_limit_reduction_and_restore(self):
        wp, record, api = self.setup_case()
        tm = Mock()
        request_change(record, wp, {1: record}, tm, 0, None, Mock(), api)
        tm.vehicle_percentage_speed_difference.assert_called_with(record['actor'], 15)
        tm.set_desired_speed.assert_not_called()
        record['junction_exit_until'] = 1
        request_change(record, wp, {1: record}, tm, .5, None, Mock(), api)
        request_change(record, wp, {1: record}, tm, 1, None, Mock(), api)
        tm.vehicle_percentage_speed_difference.assert_called_with(record['actor'], 0)
        self.assertNotIn('lane_change_speed_limited', record)

    def test_explicit_target_reduction(self):
        wp, record, api = self.setup_case()
        tm = Mock()
        request_change(record, wp, {1: record}, tm, 0, 40, Mock(), api,
                       speed_reduction_pct=20)
        tm.set_desired_speed.assert_called_with(record['actor'], 32)

    def test_accepted_request_does_not_expire_or_repeat(self):
        wp, record, api = self.setup_case()
        tm = Mock()
        request_change(record, wp, {1: record}, tm, 0, 30, Mock(), api)
        record['actor'] = actor(y=.9)
        record['progress'].points[0]['s'] = 40
        request_change(record, wp, {1: record}, tm, 1, 30, Mock(), api)
        request_change(record, wp, {1: record}, tm, 1.05, 30, Mock(), api)
        request_change(record, wp, {1: record}, tm, 60, 30, Mock(), api)
        self.assertEqual(tm.force_lane_change.call_count, 1)
        self.assertEqual(record['lane_change_reservation_state'], 'executing')
        tm.set_desired_speed.assert_called_with(record['actor'], 25.5)

    def test_unexecuted_request_retries_without_permanent_cap(self):
        wp, record, api = self.setup_case()
        tm = Mock()
        for now in (0, .05, 5, 10, 15, 40):
            request_change(record, wp, {1: record}, tm, now, 30, Mock(), api)
            self.assertEqual(record['lane_change_reservation_state'], 'committed')
        self.assertEqual(tm.force_lane_change.call_count, 3)
        request_change(record, wp, {1: record}, tm, 50, 30, Mock(), api)
        self.assertEqual(tm.force_lane_change.call_count, 4)
        record['previous_waypoint'] = wp
        other = dict(actor=actor(12, 0, 10), last_lane=(1, -2), row=dict(vehicle_id='rear'))
        guard_sweeps({1: record, 2: other}, tm, 41, 30, Mock())
        self.assertNotIn('sweep_speed_restore', other)
        wp.lane_change = 0
        record['progress'].points[0]['s'] = 40
        request_change(record, wp, {1: record}, tm, 52, 30, Mock(), api)
        tm.set_desired_speed.assert_called_with(record['actor'], 25.5)

    def test_rejected_request_does_not_retry_into_new_obstacle(self):
        wp, record, api = self.setup_case()
        tm = Mock()
        request_change(record, wp, {1: record}, tm, 0, 30, Mock(), api)
        other = dict(actor=actor(24, 3.5, 0))
        request_change(record, wp, {1: record, 2: other}, tm, 6, 30, Mock(), api)
        self.assertEqual(tm.force_lane_change.call_count, 1)

    def test_source_rear_yields_and_restores(self):
        wp, record, api = self.setup_case()
        record['previous_waypoint'] = wp
        record['lane_change_request'] = dict(road=1, source=-2, target=-1, time=0)
        record['lane_change_reservation_state'] = 'executing'
        other = dict(actor=actor(12, 0, 10), last_lane=(1, -2), row=dict(vehicle_id='rear'))
        tm = Mock()
        set_speed(tm, other['actor'], 30)
        guard_sweeps({1: record, 2: other}, tm, 1, 30, Mock())
        self.assertIn('sweep_speed_restore', other)
        tm.set_desired_speed.assert_called_with(other['actor'], 0)
        release_guards({1: record, 2: other}, tm)
        tm.set_desired_speed.assert_called_with(other['actor'], 30)

    def test_heading_settling_does_not_hold_cleared_source_lane(self):
        wp, record, _ = self.setup_case()
        record.update(previous_waypoint=wp, lane_change_reservation_state='executing',
                      lane_change_request=dict(road=1, source=-2, target=-1),
                      lane_task_source_cleared=True)
        rear = dict(actor=actor(12, 0, 10), last_lane=(1, -2), row=dict(vehicle_id='rear'),
                    sweep_guard_leader='v')
        tm = Mock()
        guard_sweeps({1: record, 2: rear}, tm, 1, 40, Mock())
        tm.set_desired_speed.assert_not_called()
        self.assertNotIn('sweep_guard_leader', rear)

    def test_safe_request_direction_and_cooldown(self):
        wp, record, api = self.setup_case()
        tm, log = Mock(), Mock()
        request_change(record, wp, {1: record}, tm, 0, 30, log, api)
        request_change(record, wp, {1: record}, tm, .05, 30, log, api)
        tm.force_lane_change.assert_called_once_with(record['actor'], False)

    def test_front_rear_and_closing_vehicle_block_request(self):
        for x, speed in [(24, 0), (16, 0), (0, 20)]:
            wp, record, api = self.setup_case()
            tm = Mock()
            request_change(record, wp, {1: record, 2: dict(actor=actor(x, 3.5, speed))}, tm, 0, 30, Mock(), api)
            tm.force_lane_change.assert_not_called()

    def test_solid_marking_waits_near_junction(self):
        wp, record, api = self.setup_case()
        wp.lane_change = 0
        record['progress'].points[0]['s'] = 40
        tm = Mock()
        request_change(record, wp, {1: record}, tm, 0, 30, Mock(), api)
        tm.force_lane_change.assert_not_called()
        tm.set_desired_speed.assert_called_with(record['actor'], 25.5)

    def test_do_not_stop_mid_maneuver_near_junction(self):
        wp, record, api = self.setup_case()
        record['actor'] = actor(y=.9)
        record['progress'].points[0]['s'] = 40
        record['lane_change_request'] = dict(time=0, target=-1)
        tm = Mock()
        request_change(record, wp, {1: record}, tm, 1, 30, Mock(), api)
        self.assertTrue(all(call[0][1] > 0 for call in tm.set_desired_speed.call_args_list))

    def test_next_adjacent_lane_does_not_inherit_previous_request_cooldown(self):
        wp, record, api = self.setup_case()
        record['lane_change_request'] = dict(time=0, target=-2)
        tm = Mock()
        request_change(record, wp, {1: record}, tm, 2, 30, Mock(), api)
        tm.force_lane_change.assert_called_once_with(record['actor'], False)

    def test_projection_does_not_hide_offroad(self):
        wp, record, api = self.setup_case()
        road_map = Mock()
        road_map.get_waypoint.return_value = wp
        self.assertTrue(driving_sample(road_map, Position(20, 1.8), None, api)[1])
        self.assertFalse(driving_sample(road_map, Position(20, 3), None, api)[1])

    def test_actual_change_requires_adjacent_permitted_lane(self):
        wp, record, api = self.setup_case()
        target = waypoint(-1, 3.5)
        road_map = Mock()
        road_map.get_waypoint.return_value = target
        road_map.get_waypoint_xodr.return_value = wp
        self.assertTrue(driving_sample(road_map, Position(20, 3.5), wp, api)[2])
        wp.lane_change = 0
        self.assertFalse(driving_sample(road_map, Position(20, 3.5), wp, api)[2])

    def test_blocked_wait_has_explicit_timeout(self):
        wp, record, api = self.setup_case()
        wp.lane_change = 0
        record['progress'].points[0]['s'] = 40
        for now in (0, 179, 180):
            request_change(record, wp, {1: record}, Mock(), now, 30, Mock(), api)
            self.assertEqual(bool(record.get('lane_change_timeout')), now == 180)

    def test_source_lane_stopped_leader_blocks_forced_sweep(self):
        wp, record, api = self.setup_case()
        record['actor'] = actor(speed=8)
        tm = Mock()
        request_change(record, wp, {1: record, 2: dict(actor=actor(35, 0, 0))},
                       tm, 1, 30, Mock(), api)
        tm.force_lane_change.assert_not_called()

    def test_competing_target_gap_is_reserved(self):
        wp, record, api = self.setup_case()
        other = dict(actor=actor(20, 7), lane_change_request=dict(time=0, target=-1, road=1))
        tm = Mock()
        request_change(record, wp, {1: record, 2: other}, tm, 1, 30, Mock(), api)
        tm.force_lane_change.assert_not_called()

    def test_auto_overtake_does_not_abandon_required_approach_lane(self):
        wp, record, api = self.setup_case()
        record['progress'].lane_obligations = [2]
        tm = Mock()
        request_change(record, wp, {1: record}, tm, 1, 30, Mock(), api)
        tm.force_lane_change.assert_called_once_with(record['actor'], False)

    def test_cruise_speed_restored_only_after_centering(self):
        wp, record, api = self.setup_case()
        wp = waypoint(-1, 3.5)
        record['progress'].lane_obligations = [2]
        record['lane_change_speed_limited'] = True
        record['actor'] = actor(y=1.5)
        tm = Mock()
        request_change(record, wp, {1: record}, tm, 1, 30, Mock(), api)
        tm.set_desired_speed.assert_not_called()
        record['actor'] = actor(y=3.5)
        request_change(record, wp, {1: record}, tm, 2, 30, Mock(), api)
        tm.set_desired_speed.assert_called_once_with(record['actor'], 30)

    def test_recentering_from_opposite_side_is_not_lane_change_start(self):
        wp, record, api = self.setup_case()
        record['actor'] = actor(y=-1.4)
        tm = Mock()
        request_change(record, wp, {1: record}, tm, 0, 30, Mock(), api)
        record['actor'] = actor(y=0)
        for now in (1, 1.05, 1.1):
            request_change(record, wp, {1: record}, tm, now, 30, Mock(), api)
        self.assertFalse(record['lane_change_request'].get('started', False))
