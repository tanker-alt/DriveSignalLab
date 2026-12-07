import sys,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from traffic_demand.runtime.lane_task_runtime import remaining_turns
from traffic_demand.runtime.lane_task_path import adjacent_path
try:import carla
except ImportError:carla=None


class HandoffTests(unittest.TestCase):
    def test_handoff_restores_only_untraversed_turns(self):
        mon=NS(stage_index=3,stages=[{'key':('road',1)},{'key':('junction',10)},
                                   {'key':('road',2)},{'key':('road',3)},
                                   {'key':('junction',20)}])
        r=dict(progress=mon,route_movements=[dict(movement='left'),dict(movement='right')])
        self.assertEqual(remaining_turns(r),['Right'])

    @unittest.skipIf(carla is None,'CARLA value types unavailable')
    def test_short_path_never_crosses_forbidden_lane_marking(self):
        root=Path(__file__).resolve().parents[1]
        m=carla.Map('offline',(root/'maps/baselines/cross_3x3/map.xodr').read_text())
        wp=m.get_waypoint_xodr(10004,-1,10)
        path=adjacent_path(wp,-2,carla)
        self.assertIsNotNone(path)
        self.assertAlmostEqual(path[0].distance(wp.transform.location),0,places=4)
        self.assertIsNone(adjacent_path(m.get_waypoint_xodr(10004,-1,125),-2,carla))
        self.assertIsNone(adjacent_path(wp,-3,carla))


@unittest.skipIf(carla is None,'CARLA value types unavailable')
class DriverSafetyTests(unittest.TestCase):
    def driver(self):
        from traffic_demand.runtime.lane_task_driver import LaneTaskDriver
        d=LaneTaskDriver.__new__(LaneTaskDriver)
        d.speed_limit_kmh=None
        transform=carla.Transform(carla.Location(),carla.Rotation())
        d.source=NS(road_id=1,lane_id=-1,transform=transform)
        d.target=-2;d.api=carla;d.path=[carla.Location(x=k) for k in range(46)]
        d.transition_length_m=35
        d.phase='executing'
        d.stable_since=None;d.controller=Mock();d.controller.run_step.return_value=carla.VehicleControl()
        a=Mock();a.id=1;a.bounding_box=carla.BoundingBox(carla.Location(),carla.Vector3D(2,1,1))
        a.get_location.return_value=carla.Location();a.get_transform.return_value=transform
        a.get_velocity.return_value=carla.Vector3D(5,0,0);a.get_speed_limit.return_value=40
        d.actor=a;m=Mock();m.get_waypoint.return_value=d.source
        return d,m

    def test_final_safety_cap_limits_pid_target(self):
        d,m=self.driver();d.step(0,d.source,dict(actor=d.actor),[],NS(stops={},lights={}),7)
        self.assertEqual(d.controller.run_step.call_args[0][0],7)

    def test_target_lane_red_brakes_before_front_reaches_line(self):
        d,m=self.driver();light=Mock();light.get_state.return_value='Red'
        signals=NS(stops={(1,-2):dict(signal_id='target',x=3,y=0,dx=1,dy=0)},lights={'target':light})
        control,done,reason=d.step(0,d.source,dict(actor=d.actor),[],signals)
        self.assertEqual(reason,'task_red_braking')
        self.assertEqual(control.throttle,0);self.assertEqual(control.brake,1)
        self.assertFalse(done)

    def test_source_is_released_by_footprint_before_heading_settles(self):
        d,_=self.driver()
        target=NS(road_id=1,lane_id=-2,transform=carla.Transform(carla.Location(x=34,y=3.5)))
        d.actor.get_location.return_value=carla.Location(x=34,y=3.5)
        record=dict(actor=d.actor,frame_waypoint=target,lateral_contained=True)
        self.assertTrue(d.source_lane_cleared(record))
        record['lateral_contained']=False
        self.assertFalse(d.source_lane_cleared(record))
        record['lateral_contained']=True
        target.transform.location = carla.Location(x=31.9,y=3.5)
        d.actor.get_location.return_value=target.transform.location
        self.assertTrue(d.source_lane_cleared(record))

    def test_settling_looks_forward_after_consuming_reference(self):
        d,_=self.driver()
        location = carla.Location(x=47, y=3.5)
        d.actor.get_location.return_value = location
        next_point = carla.Location(x=50, y=3.5)
        ahead = NS(road_id=1, lane_id=-2, is_junction=False, transform=carla.Transform(next_point))
        waypoint = NS(road_id=1, lane_id=-2, transform=carla.Transform(location), next=lambda distance: [ahead])
        d.step(0, waypoint, dict(actor=d.actor), [], NS(stops={}, lights={}), 30)
        self.assertEqual(d.controller.run_step.call_args[0][1].transform.location, next_point)

    def test_settling_obeys_target_signal_after_source_lane_clears(self):
        d,_=self.driver()
        source, target = Mock(), Mock()
        source.get_state.return_value='Red'
        target.get_state.return_value='Green'
        stop=dict(x=3,y=0,dx=1,dy=0)
        signals=NS(stops={(1,-1):dict(stop,signal_id='source'),(1,-2):dict(stop,signal_id='target')},
                   lights=dict(source=source,target=target))
        waypoint=NS(road_id=1,lane_id=-2,transform=d.source.transform,next=lambda distance: [])
        record=dict(actor=d.actor,lane_task_source_cleared=True)
        d.step(0,waypoint,record,[],signals,30)
        self.assertEqual(d.controller.run_step.call_args[0][0],30)
        target.get_state.return_value='Red'
        control,_,reason=d.step(.05,waypoint,record,[],signals,30)
        self.assertEqual((control.brake,reason),(1,'task_red_braking'))

    def test_yellow_limits_pid_and_keeps_the_initial_decision(self):
        d,_=self.driver()
        light=Mock(); light.get_state.return_value='Yellow'
        line=dict(signal_id='target',x=8,y=0,dx=1,dy=0)
        signals=NS(stops={(1,-2):line},lights={'target':light})
        record=dict(actor=d.actor)
        _,_,reason=d.step(0,d.source,record,[],signals,34)
        self.assertEqual(reason,'task_yellow_braking')
        self.assertTrue(record['task_yellow_decisions']['target'])
        d.actor.get_location.return_value=carla.Location(x=5)
        d.actor.get_transform.return_value=carla.Transform(carla.Location(x=5))
        control,_,reason=d.step(.05,d.source,record,[],signals,34)
        self.assertEqual((control.brake,reason),(1,'task_yellow_braking'))

    def test_yellow_too_close_to_stop_rechecks_on_red(self):
        d,_=self.driver()
        light=Mock(); light.get_state.return_value='Yellow'
        signals=NS(stops={(1,-2):dict(signal_id='target',x=3,y=0,dx=1,dy=0)},
                   lights={'target':light})
        record=dict(actor=d.actor)
        _,_,reason=d.step(0,d.source,record,[],signals,34)
        self.assertEqual(reason,'task_map_limit')
        light.get_state.return_value='Red'
        control,_,reason=d.step(.05,d.source,record,[],signals,34)
        self.assertEqual((control.brake,reason),(1,'task_red_braking'))

    def test_recovery_returns_to_source_only_with_full_containment(self):
        d,_=self.driver()
        d.source.next=lambda distance: []
        d.source.get_left_lane=lambda: None
        d.source.get_right_lane=lambda: None
        d.actor.get_velocity.return_value=carla.Vector3D()
        record=dict(actor=d.actor,lateral_contained=False,continuous_stopped_s=26,no_progress_s=26)
        signals=NS(stops={},lights={})
        d.step(26,d.source,record,[],signals,34)
        self.assertEqual(d.phase,'executing')
        record['lateral_contained']=True
        d.step(26.05,d.source,record,[],signals,34)
        self.assertEqual(d.phase,'returning_to_source')
        self.assertEqual(d.controller.run_step.call_args[0][0],12)

    def test_straddled_recovery_crawls_only_with_current_clearance(self):
        d,_=self.driver()
        d.actor.get_velocity.return_value=carla.Vector3D()
        location=carla.Location(x=6.)
        d.recovery_target=Mock(return_value=(-2, location))
        record=dict(actor=d.actor, lateral_contained=False, continuous_stopped_s=26,
                    no_progress_s=26, lane_task_recovery_cap_kmh=30)
        signals=NS(stops={},lights={})
        d.step(26,d.source,record,[],signals,0)
        self.assertEqual(d.controller.run_step.call_args[0][0],6.)
        self.assertTrue(d.recovering)
        record.update(continuous_stopped_s=0, no_progress_s=0, lane_task_recovery_cap_kmh=30)
        d.recovery_target.return_value=None
        control,done,_=d.step(26.05,d.source,record,[],signals,0)
        self.assertEqual(control.brake,1.)
        self.assertFalse(done)
