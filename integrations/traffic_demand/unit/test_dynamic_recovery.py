import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src'))
from traffic_demand.runtime.dynamic_recovery import RecoveryPlanner, recover
from unittest.mock import Mock


class RecoveryTests(unittest.TestCase):
    def test_cached_directed_path_keeps_destination(self):
        graph = NS(edges={1: {2, 3}, 2: {1, 4}, 3: {5}, 4: set(), 5: set()})
        planner = RecoveryPlanner(graph)
        self.assertEqual(planner.path(1, 4), [1, 2, 4])
        self.assertIs(planner.path(1, 4), planner.path(1, 4))
        self.assertIsNone(planner.path(5, 4))
        self.assertEqual(planner.path(1, 5), [1, 3, 5])

    def test_no_route_is_bounded_and_does_not_reset_monitor(self):
        monitor = NS(violation='unexpected_road_or_junction', points=[{'road_id': 4}])
        record = dict(progress=monitor, row={'vehicle_id': 'v'})
        planner = Mock()
        planner.route.return_value = None
        tm = Mock()
        for now in (0, 1, 10, 11, 20, 40):
            self.assertFalse(recover(record, NS(is_junction=False), planner, tm, now, Mock(), Mock(), {}))
        self.assertEqual(planner.route.call_count, 3)
        self.assertIs(record['progress'], monitor)
        tm.set_path.assert_not_called()

    def test_no_replan_inside_junction_or_for_illegal_motion(self):
        planner = Mock()
        record = dict(progress=NS(violation='illegal_lane_change'))
        self.assertFalse(recover(record, NS(is_junction=True), planner, Mock(), 0, Mock(), Mock(), {}))
        self.assertFalse(recover(record, NS(is_junction=False), planner, Mock(), 0, Mock(), Mock(), {}))
        planner.route.assert_not_called()

    def test_success_replaces_guidance_preserves_original_evidence(self):
        from traffic_demand.runtime.semantic_progress import SemanticProgress
        points = [dict(x=i, y=0, z=0, road_id=4, lane_id=-1, section_id=0, s=i, yaw=0)
                  for i in range(31)]
        old = SemanticProgress(points)
        old.violation = 'unexpected_road_or_junction'
        old.last_diagnostic = {'reason': old.violation}
        record = dict(progress=old, actor=Mock(), row={'vehicle_id': 'v'},
                      lane_change_request={'started': True}, lane_change_timeout=True)
        planner = Mock()
        planner.route.return_value = points
        tm = Mock()
        self.assertTrue(recover(record, NS(is_junction=False), planner, tm, 0, Mock(), Mock(), {}))
        self.assertEqual(record['original_destination'], points[-1])
        self.assertIsNone(record['progress'].violation)
        self.assertEqual(record['replan_history'][0]['evidence']['semantic_violation'], old.violation)
        self.assertNotIn('lane_change_timeout', record)
        tm.set_route.assert_called_once_with(record['actor'], [])
        tm.set_path.assert_called_once()
