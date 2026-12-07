from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

import carla

from traffic_demand.route_adapter.route_topology import LaneGraph
from traffic_demand.runtime.forward_safety import forward_limit
from traffic_demand.runtime.junction_admission import JunctionAdmission


class JunctionAdmissionTests(unittest.TestCase):
    def gate(self, name):
        root = Path(__file__).resolve().parents[1]
        road_map = carla.Map(name, (root/'maps/baselines'/name/'map.xodr').read_text(encoding='utf-8-sig'))
        graph = LaneGraph(road_map)
        stops = {(key[0], key[2]): {} for key, (start, _) in graph.segments.items() if not start.is_junction}
        return JunctionAdmission(graph, NS(stops=stops))

    def record(self, gate, actor, connector, distance):
        source = gate.movements[connector][0]
        wp = gate.graph.segments[source][1]
        point = dict(road_id=connector[0], section_id=connector[1], lane_id=connector[2])
        return dict(actor=Mock(id=actor), row={'vehicle_id':str(actor)}, frame_waypoint=wp,
                    last_speed_mps=0., signal_wait=dict(state='Green', front_to_stop_m=-distance),
                    progress=NS(stage_index=0, stages=[{}, {'first':0}], points=[point]),
                    bounding_box=carla.BoundingBox(carla.Location(), carla.Vector3D(2.347, 1.044, .72)))

    def test_archived_crossing_conflicts_release_after_tail_passes(self):
        for name, roads in (('cross_3x3', (30104, 30106)),):
            with self.subTest(name=name):
                gate = self.gate(name)
                a, b = [(road, 0, -1) for road in roads]
                self.assertIn(b, gate.conflicts[a])
                first, second = self.record(gate, 1, a, 2.), self.record(gate, 2, b, 3.)
                active, log = {1:first, 2:second}, Mock()
                gate.update(active, 0., log)
                self.assertEqual(gate.granted, {1:a})
                self.assertIn(2, gate.held)
                first['signal_wait']['front_to_stop_m'] = .1
                gate.update(active, .05, log)
                self.assertEqual(gate.committed, {1:a})
                target = gate.movements[a][1]
                wp = gate.graph.segments[target][0]
                first['frame_waypoint'] = wp
                gate.update(active, .1, log)
                station = gate.occupied_station(first,a)
                self.assertEqual(2 in gate.held, station-2.347 < gate.conflict_end[a,b]+1.5)
                first['frame_waypoint'] = gate.graph.segments[target][1]
                gate.update(active, .15, log)
                self.assertNotIn(1, gate.committed)
                self.assertEqual(gate.granted, {2:b})

    def test_parallel_connectors_keep_independent_admission_and_emergency_brake(self):
        gate = self.gate('heterogeneous_3x3')
        a, b = (80102, 0, -1), (80103, 0, -1)
        self.assertNotIn(b, gate.conflicts[a])
        first, second = self.record(gate, 1, a, 2.), self.record(gate, 2, b, 3.)
        gate.update({1:first, 2:second}, 0., Mock())
        self.assertEqual(gate.granted, {1:a, 2:b})
        for record, lane, x, y, yaw in ((first, a, 1001.598, -986.531, -92.04),
                                        (second, b, 1004.249, -986.770, -108.74)):
            position = carla.Location(x=x,y=y)
            record.update(junction_movement=lane, last_lane=(lane[0],lane[2]),
                          frame_sample=dict(location=position, transform=carla.Transform(position, carla.Rotation(yaw=yaw)),
                                            velocity=carla.Vector3D()))
        frame = NS(max_length=2.347, neighbors=lambda record, radius: (first, second))
        self.assertEqual(forward_limit(first, frame)[0], 0.)
        self.assertEqual(forward_limit(second, frame)[0], 0.)
        self.assertIsNone(forward_limit(first, frame, gate))
        self.assertIsNone(forward_limit(second, frame, gate))
        first['frame_sample']['velocity'] = carla.Vector3D(y=-2.)
        self.assertTrue(forward_limit(first, frame, gate)[3])

    def test_green_entry_with_no_receiving_space_yields(self):
        gate = self.gate('cross_3x3')
        a = (30104, 0, -1)
        first = self.record(gate, 1, a, 2.)
        target = gate.movements[a][1]
        front = self.record(gate, 2, a, 3.)
        front['frame_waypoint'] = gate.graph.segments[target][0]
        front.pop('signal_wait')
        gate.update({1:first, 2:front}, 0., Mock())
        self.assertEqual(first['junction_admission_hold']['reason'], 'exit_lane_full')

    def test_same_connector_follower_can_enter_with_safe_headway_and_room(self):
        gate = self.gate('cross_3x3')
        connector = (30104, 0, -1)
        lane = gate.graph.segments[connector]
        point = lambda station: gate.graph.map.get_waypoint_xodr(connector[0], connector[2], station)
        front = self.record(gate, 1, connector, 0.)
        follower = self.record(gate, 2, connector, 1.)
        active = {1:front, 2:follower}
        log = Mock()
        front['frame_waypoint'] = point(lane[0].s+.5)
        gate.update(active, 0., log)
        self.assertIn(2, gate.held)
        front['frame_waypoint'] = point(lane[0].s+min(8.5, abs(lane[1].s-lane[0].s)-.01))
        gate.update(active, .05, log)
        self.assertEqual(gate.granted, {2:connector})
        follower['last_speed_mps'] = 8.
        gate.update(active, .1, log)
        self.assertIn(2, gate.held)
