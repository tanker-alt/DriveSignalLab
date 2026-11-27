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
