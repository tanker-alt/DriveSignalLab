import unittest
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from traffic_demand.runtime.necessary_lane_task import NecessaryLaneTask


class TaskTests(unittest.TestCase):
    def step(self,t,now=0,**kw):
        args=dict(road=1,lane=-1,x=0,y=0,yaw_error=0,offset=0,speed=7,
                  legal_distance=145,gap_safe=True)
        args.update(kw)
        return t.step(now,**args)

    def test_short_window_fails_explicitly_without_issuing_request(self):
        t=NecessaryLaneTask(1,[-2,-3])
        self.assertIsNone(self.step(t,legal_distance=15))
        self.assertEqual(t.reason,'insufficient_legal_execution_budget')

    def test_request_is_not_resent_when_tm_does_not_execute(self):
        t=NecessaryLaneTask(1,[-2])
        self.assertEqual(self.step(t),-2)
        self.assertIsNone(self.step(t,now=1))
        self.step(t,now=10)
        self.assertEqual(t.reason,'request_not_executed')

    def test_red_and_gap_constraints_do_not_grant_motion(self):
        t=NecessaryLaneTask(1,[-2])
        self.assertIsNone(self.step(t,red_wait_s=20,stop_distance=15))
        self.assertIsNone(self.step(t,now=1,gap_safe=False))

    def test_completion_needs_actual_lane_and_stability_duration(self):
        t=NecessaryLaneTask(1,[-2])
        self.step(t)
        self.step(t,now=1,lane=-2)
        self.assertNotEqual(t.state,'complete')
        self.step(t,now=1.5,lane=-2)
        self.assertEqual(t.state,'complete')

    def test_uncertain_future_cooldown_does_not_reject_long_legal_road(self):
        t=NecessaryLaneTask(1,[-2,-3])
        self.assertEqual(self.step(t,speed=8,legal_distance=115),-2)

    def test_tm_estimate_does_not_override_conservative_observed_anchor(self):
        t=NecessaryLaneTask(1,[-2,-3])
        self.step(t,speed=2,forward_x=0,forward_y=-1)
        self.step(t,now=1,lane=-2,x=0,y=-20)
        self.step(t,now=1.5,lane=-2,x=0,y=-20)
        self.assertEqual(t.request_change_over,(0,-5))
        self.assertEqual(t.cooldown_anchor,(0,-20))

    def test_motion_evidence_is_sticky_and_red_pause_not_delivery_failure(self):
        t=NecessaryLaneTask(1,[-2]);self.step(t)
        self.step(t,now=1,yaw_error=8,offset=.5)
        self.step(t,now=40,red_wait_s=20,stop_distance=10,speed=0)
        self.assertEqual(t.state,'executing')
        self.assertEqual(t.reason,'red_paused_keep_physical_protection')
        self.step(t,now=41,lane=-2)
        self.step(t,now=41.5,lane=-2)
        self.assertEqual(t.state,'complete')

    def test_near_stop_green_tail_defers_instead_of_starting(self):
        t=NecessaryLaneTask(1,[-2])
        self.assertIsNone(self.step(t,green_remaining_s=2,stop_distance=25))
        self.assertEqual(t.reason,'green_tail_too_short_for_settling')
