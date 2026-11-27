import unittest
from test_planned_lane_change import waypoint
from traffic_demand.runtime.gap_negotiation import lane_window, next_green, gap_opportunity
from types import SimpleNamespace as NS


class WindowTests(unittest.TestCase):
    def test_upstream_gap_requires_space_cooldown_and_signal_budget(self):
        window=dict(legal_distance_m=140,required_distance_estimate_m=40)
        green=dict(wait_s=0,green_s=20)
        self.assertIsNotNone(gap_opportunity(window,8,-130,green,10,5))
        self.assertIsNone(gap_opportunity(window,8,-30,green,10,5))
        self.assertIsNone(gap_opportunity(window,8,-130,dict(wait_s=30,green_s=15),10,5))
        self.assertIsNone(gap_opportunity(dict(window,required_distance_estimate_m=135),8,-150,green,10,5))
        self.assertIsNone(gap_opportunity(window,0,-130,green,0,2))
        self.assertIsNone(gap_opportunity(window,8,-130,dict(wait_s=0,green_s=1),10,5))

    def test_fixed_signal_prediction_respects_offset_and_green_remaining(self):
        plan={'units':[dict(kind='cross',signal_ids=['a'],always_green=[],
                           initial_all_red_s=2,offset_s=0,nominal_cycle_s=10,
                           stages=[dict(seconds=4,states={'a':'Green'}),
                                   dict(seconds=6,states={'a':'Red'})])]}
        self.assertEqual(next_green(plan,'a',0),dict(wait_s=2,green_s=4))
        self.assertEqual(next_green(plan,'a',3),dict(wait_s=0,green_s=3))
        self.assertEqual(next_green(plan,'a',8),dict(wait_s=4,green_s=4))

    def test_window_ends_at_forbidden_marking(self):
        api=NS(LaneChange=NS(Left=1,Right=2));w=waypoint()
        def make(s):
            p=waypoint();p.s=s;p.lane_change=3 if s<40 else 0
            p.get_left_lane=lambda:waypoint(-1,3.5)
            p.next=lambda distance:[make(s+distance)]
            return p
        result=lane_window(make(20),{'lanes':[-2,-1]},1,8,api)
        self.assertEqual(result['legal_distance_m'],20)
        self.assertTrue(result['urgent'])
