"""Bounded local route progress, ordered road/lane evidence and exit crossing."""
import math
from collections import deque


class RouteProgress:
    def __init__(self, points, exit_buffer_m=0.0, junction_by_road=None):
        self.points = points
        self.index = 0
        self.last_plane = None
        self.visited = []
        self.max_error_m = 0.0
        self.bad_ticks = 0
        self.junction_by_road = junction_by_road or {}
        self.projection_corrections = 0
        self.recent_diagnostics = deque(maxlen=20)
        self.last_diagnostic = None
        self.exit_index = len(points)-1
        distance = 0.0
        while self.exit_index > 1 and distance < exit_buffer_m:
            a, b = points[self.exit_index], points[self.exit_index-1]
            if (b['road_id'], b['lane_id']) != (points[-1]['road_id'], points[-1]['lane_id']):
                raise ValueError('exit buffer leaves final exit lane')
            distance += math.hypot(a['x']-b['x'], a['y']-b['y'])
            self.exit_index -= 1
        self.expected = []
        for p in points:
            key = (p['road_id'], p['lane_id'])
            if not self.expected or self.expected[-1] != key:
                self.expected.append(key)
        self.segment_index = 0
        self.segment_for_point = []
        index, previous = -1, None
        for p in points:
            key = (p['road_id'], p['lane_id'])
            if key != previous:
                index += 1
                previous = key
            self.segment_for_point.append(index)

    def update(self, x, y, z, actual_lane, max_step_m=8.0, yaw=None, projected_junction=None):
        low = max(0, self.index - 3)
        high = min(len(self.points), self.index + int(max_step_m) + 10)
        nearest = min(range(low, high), key=lambda i: (self.points[i]['x']-x)**2 + (self.points[i]['y']-y)**2)
        point = self.points[nearest]
        error = math.hypot(point['x']-x, point['y']-y)
        self.max_error_m = max(self.max_error_m, error)
        segment = self.segment_for_point[nearest]
        raw_lane = actual_lane
        expected_lane = (point['road_id'], point['lane_id'])
        heading_error = abs((yaw-point.get('yaw', 0)+180) % 360-180) if yaw is not None else None
        expected_junction = self.junction_by_road.get(point['road_id'])
        corrected = (raw_lane is not None and raw_lane != expected_lane and
                     expected_junction is not None and expected_junction >= 0 and
                     projected_junction == expected_junction and
                     segment == self.segment_index and bool(self.visited) and self.visited[-1] == expected_lane and
                     error <= 0.9 and abs(point['z']-z) <= 0.5 and
                     heading_error is not None and heading_error <= 20)
        if corrected:
            actual_lane = expected_lane
            self.projection_corrections += 1
        # Adjacent segment projection ambiguity is tolerated near road joins.
        legal = actual_lane in self.expected[max(0, segment-1):segment+2]
        bad = error > 3.5 or abs(point['z']-z) > 3 or not legal
        if actual_lane and (not self.visited or self.visited[-1] != actual_lane):
            if actual_lane in self.expected[self.segment_index:self.segment_index+3]:
                self.segment_index = self.expected.index(actual_lane, self.segment_index)
                self.visited.append(actual_lane)
            elif actual_lane != self.expected[max(0, self.segment_index-1)]:
                bad = True
        self.bad_ticks = self.bad_ticks + 1 if bad else 0
        self.last_diagnostic = dict(x=x, y=y, z=z, yaw=yaw, nearest_index=nearest,
            raw_projected_lane=raw_lane, resolved_lane=actual_lane, expected_lane=expected_lane,
            position_error_m=error, heading_error_deg=heading_error,
            projected_junction=projected_junction, expected_junction=expected_junction,
            projection_corrected=corrected, bad=bad, consecutive_bad_ticks=self.bad_ticks)
        if bad or corrected:
            self.recent_diagnostics.append(self.last_diagnostic)
        if not bad:
            self.index = max(self.index, nearest)
        end, before = self.points[self.exit_index], self.points[self.exit_index-1]
        dx, dy = end['x']-before['x'], end['y']-before['y']
        length = math.hypot(dx, dy)
        plane = ((x-end['x'])*dx+(y-end['y'])*dy)/length
        lateral = abs((x-end['x'])*dy-(y-end['y'])*dx)/length
        crossed = (self.last_plane is not None and self.last_plane < 0 <= plane and lateral < 2.5
                   and self.index >= self.exit_index-5 and actual_lane == self.expected[-1]
                   and self.segment_index == len(self.expected)-1
                   and self.visited == self.expected and not bad)
        self.last_plane = plane
        return crossed, self.bad_ticks >= 10

    def evidence(self):
        return dict(route_progress_index=self.index, route_points=len(self.points),
                    exit_plane_point=self.points[self.exit_index], exit_plane_index=self.exit_index,
                    expected_road_lanes=self.expected, observed_road_lanes=self.visited,
                    projection_correction_ticks=self.projection_corrections,
                    recent_route_diagnostics=list(self.recent_diagnostics),
                    max_route_error_m=self.max_error_m)
