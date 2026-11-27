"""Failure-driven regressions: physical occupancy, leases and exit contracts."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src'))
from test_planned_lane_change import actor, waypoint
import test_planned_lane_change as fixtures
from traffic_demand.runtime.planned_lane_change import guard_sweeps, maintain_request, prepare_intents
from traffic_demand.runtime.lane_change_coordinator import rear_braking_safe, has_priority, intent
from traffic_demand.runtime.semantic_progress import SemanticProgress
from traffic_demand.runtime.dynamic_recovery import recover


class CooperationTests(unittest.TestCase):
    def test_stopped_sweeping_vehicle_remains_a_physical_obstacle(self):
        front = dict(actor=actor(20, 1, 0), row={'vehicle_id':'front'}, previous_waypoint=waypoint(),
                     last_lane=(1,-2), lane_change_reservation_state='executing',
                     lane_change_request=dict(road=1,source=-2,target=-1,time=0,started=True),
                     continuous_stopped_s=30, no_progress_s=30)
        rear = dict(actor=actor(12,0,8),row={'vehicle_id':'rear'},last_lane=(1,-2))
        front['speed_policy_command'] = (30, 0)
        rear['speed_policy_command'] = (30, 0)
        tm=Mock()
        guard_sweeps({1:front,2:rear},tm,31,30,Mock())
        tm.set_desired_speed.assert_called_with(rear['actor'],0)

    def test_invalid_route_releases_claim_without_erasing_footprint_or_violation(self):
        wp, rec, _=fixtures.ChangeTests().setup_case()
        rec.update(lane_change_request=dict(road=1,source=-2,target=-1,time=0,started=True),
                   sweep_occupancy={'road':1,'lanes':[-2,-1]})
        rec['progress'].violation='illegal_lane_change'
        maintain_request(rec,wp,Mock(),100,None,Mock(),invalid=True)
        self.assertNotIn('lane_change_request',rec)
        self.assertEqual(rec['sweep_occupancy']['lanes'],[-2,-1])
        self.assertEqual(rec['progress'].violation,'illegal_lane_change')

    def test_same_gap_has_one_winner_independent_of_dictionary_order(self):
        a=dict(row={'vehicle_id':'a'});b=dict(row={'vehicle_id':'b'})
        a['lane_change_intent']=intent(a,1,-1,-2,0)
        b['lane_change_intent']=intent(b,1,-3,-2,0)
        for active in ({1:a,2:b},{2:b,1:a}):
            self.assertTrue(has_priority(a,active,a['lane_change_intent'],1)[0])
            self.assertFalse(has_priority(b,active,b['lane_change_intent'],1)[0])

    def test_live_gap_lease_cannot_be_stolen_by_new_older_id(self):
        a=dict(row={'vehicle_id':'a'});b=dict(row={'vehicle_id':'b'})
        a['lane_change_intent']=intent(a,1,-1,-2,0)
        b['lane_change_intent']=intent(b,1,-3,-2,0)
        b['lane_change_request']=dict(time=0,started=False)
        self.assertFalse(has_priority(a,{1:a,2:b},a['lane_change_intent'],1)[0])

    def test_braking_envelope_rejects_fast_follower_despite_large_raw_gap(self):
        self.assertFalse(rear_braking_safe(20,8,35))
        self.assertTrue(rear_braking_safe(8,8,10))
        self.assertTrue(rear_braking_safe(10,8,30))

    def test_replanning_keeps_original_acceptance_plane_and_completes_before_path_end(self):
        points=[dict(x=i,y=0,z=0,road_id=4,lane_id=-1,section_id=0,s=i,yaw=0) for i in range(101)]
        old=SemanticProgress(points,exit_buffer_m=20);old.violation='unexpected_road_or_junction'
        old.last_diagnostic={'reason':old.violation}
        rec=dict(progress=old,actor=Mock(),row={'vehicle_id':'v'})
        planner=Mock();planner.route.return_value=points[50:]
        self.assertTrue(recover(rec,NS(is_junction=False),planner,Mock(),0,Mock(),Mock(),{}))
        monitor=rec['progress'];self.assertEqual(monitor.exit_contract['x'],80)
        self.assertFalse(monitor.update(79,0,0,(4,-1),yaw=0)[0])
        self.assertTrue(monitor.update(81,0,0,(4,-1),yaw=0)[0])


if __name__=='__main__': unittest.main()
