from copy import deepcopy
import unittest

from traffic_demand.runtime.scenario import same_route_geometry


class FrozenRouteGeometryTests(unittest.TestCase):
    def test_allows_small_geometry_drift_and_preserves_route_contract(self):
        original = {'exit_id': 'east', 'route': [
            {'road_id': 1, 'lane_id': -1, 'x': 2., 's': 1., 'yaw': 30.}]}
        rebuilt = deepcopy(original)
        rebuilt['route'][0].update(x=2.000001, yaw=30.000025)
        self.assertTrue(same_route_geometry(original, rebuilt))
        rebuilt['route'][0]['x'] = 2.01
        self.assertFalse(same_route_geometry(original, rebuilt))
        rebuilt['route'][0].update(x=2., lane_id=-2)
        self.assertFalse(same_route_geometry(original, rebuilt))
        rebuilt['route'][0]['lane_id'] = -1
        rebuilt['exit_id'] = 'west'
        self.assertFalse(same_route_geometry(original, rebuilt))
