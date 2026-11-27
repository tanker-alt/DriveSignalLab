"""Route obligations independent of the timing/shape of a lane-change spline."""
import math
from .vehicle_registry import RouteProgress


class SemanticProgress(RouteProgress):
    policy = 'road_junction_lane_obligations_v1'

    def __init__(self, points, exit_buffer_m=20, junction_by_road=None, exit_contract=None):
        super().__init__(points, exit_buffer_m, junction_by_road)
        self.exit_contract = dict(exit_contract or points[self.exit_index])
        self.stages = []
        for i, p in enumerate(points):
            junction = self.junction_by_road.get(p['road_id'])
            key = ('junction', junction) if junction is not None and junction >= 0 else ('road', p['road_id'])
            if not self.stages or self.stages[-1]['key'] != key:
                self.stages.append(dict(key=key, first=i, last=i, lanes=[]))
            stage = self.stages[-1]
            stage['last'] = i
            if not stage['lanes'] or stage['lanes'][-1] != p['lane_id']:
                stage['lanes'].append(p['lane_id'])
        self.stage_index = -1
        self.observed_stages = []
        self.lane_obligations = [0] * len(self.stages)
        self.lane_evidence = [[] for _ in self.stages]
        self.violation = None
        self.previous_position = None
        self.exit_confirmed = False

    def update(self, x, y, z, actual_lane, max_step_m=8, yaw=None,
               projected_junction=None, driving_area=True, lane_change_allowed=True):
        key = None
        if actual_lane:
            key = (('junction', projected_junction) if projected_junction is not None and projected_junction >= 0
                   else ('road', actual_lane[0]))
        reason = None
        if not driving_area or actual_lane is None:
            reason = 'outside_driving_area'
        elif not lane_change_allowed:
            reason = 'illegal_lane_change'
        elif self.previous_position is not None and sum((a-b)**2 for a, b in zip(self.previous_position, (x, y, z))) > max_step_m**2:
            reason = 'discontinuous_motion'
        self.previous_position = (x, y, z)
        if reason is None:
            current = self.stages[self.stage_index] if self.stage_index >= 0 else None
            if current is None or key != current['key']:
                nxt = self.stage_index + 1
                if nxt >= len(self.stages) or key != self.stages[nxt]['key']:
                    reason = 'unexpected_road_or_junction'
                elif (current and current['key'][0] == 'road'
                      and self.lane_obligations[self.stage_index] != len(current['lanes'])
                      and key[0] != 'junction'):
                    reason = 'required_lane_change_not_completed'
                elif (current and current['key'][0] == 'road'
                      and self.lane_obligations[self.stage_index] != len(current['lanes'])
                      and key[0] == 'junction'
                      and not any(s['key'][0] == 'road' for s in self.stages[nxt+1:])):
                    reason = 'required_lane_change_not_completed'
                else:
                    self.stage_index = nxt
                    self.observed_stages.append(list(key))
            if reason is None:
                stage = self.stages[self.stage_index]
                if stage['key'][0] == 'road':
                    if actual_lane[1] * stage['lanes'][0] <= 0:
                        reason = 'opposing_direction_lane'
                    else:
                        n = self.lane_obligations[self.stage_index]
                        if n < len(stage['lanes']) and actual_lane[1] == stage['lanes'][n]:
                            self.lane_obligations[self.stage_index] += 1
                            self.lane_evidence[self.stage_index].append(dict(road_id=actual_lane[0],
                                lane_id=actual_lane[1], x=x, y=y, z=z))
                # Geometry is diagnostic only. Search the current road/junction,
                # so a delayed lane change cannot freeze the local projection.
                nearest = min(range(stage['first'], stage['last']+1),
                              key=lambda i: (self.points[i]['x']-x)**2+(self.points[i]['y']-y)**2)
                self.index = max(self.index, nearest)
        self.bad_ticks = self.bad_ticks + 1 if reason else 0
        if self.bad_ticks >= 10 or reason in ('illegal_lane_change', 'discontinuous_motion'):
            self.violation = self.violation or reason
        point = self.points[self.index]
        error = math.hypot(point['x']-x, point['y']-y)
        self.max_error_m = max(self.max_error_m, error)
        self.last_diagnostic = dict(x=x, y=y, z=z, yaw=yaw, nearest_index=self.index,
            raw_projected_lane=actual_lane, resolved_lane=actual_lane,
            expected_lane=(point['road_id'], point['lane_id']), position_error_m=error,
            heading_error_deg=None, projected_junction=projected_junction,
            expected_junction=self.junction_by_road.get(point['road_id']),
            projection_corrected=False, bad=bool(reason), reason=reason,
            consecutive_bad_ticks=self.bad_ticks, stage_index=self.stage_index)
        if reason:
            self.recent_diagnostics.append(self.last_diagnostic)
        end, before = self.exit_contract, self.points[self.exit_index-1]
        if 'yaw' in end:
            dx, dy = math.cos(math.radians(end['yaw'])), math.sin(math.radians(end['yaw']))
        else:
            dx, dy = end['x']-before['x'], end['y']-before['y']
        length = math.hypot(dx, dy)
        plane = ((x-end['x'])*dx+(y-end['y'])*dy)/length
        lateral = abs((x-end['x'])*dy-(y-end['y'])*dx)/length
        complete = (self.stage_index == len(self.stages)-1 and
                    all(s['key'][0] == 'junction' or self.lane_obligations[i] == len(s['lanes'])
                        for i, s in enumerate(self.stages)))
        # The exit is a bounded terminal zone. A legal lane change can finish
        # just after the plane; requiring a second crossing strands that car.
        crossed = (complete and not reason and not self.violation and not self.exit_confirmed
                   and self.last_plane is not None and 0 <= plane <= 20 and lateral < 2.5
                   and actual_lane == self.expected[-1])
        self.last_plane = plane
        if crossed:
            self.exit_confirmed = True
            self.index = max(self.index, self.exit_index)
        return crossed, bool(self.violation)

    def evidence(self):
        result = super().evidence()
        result['exit_plane_point'] = dict(self.exit_contract)
        result.update(route_monitor_policy=self.policy,
                      expected_stages=[list(s['key']) for s in self.stages],
                      observed_stages=self.observed_stages,
                      required_lane_sequences=[s['lanes'] if s['key'][0] == 'road' else [] for s in self.stages],
                      lane_obligation_counts=self.lane_obligations,
                      lane_obligation_evidence=self.lane_evidence,
                      semantic_violation=self.violation, exit_confirmed=self.exit_confirmed)
        return result


def validate_completion(trip, monitor):
    """Check recorded semantic obligations against the independently rebuilt route."""
    expected = [list(s['key']) for s in monitor.stages]
    lanes = [s['lanes'] if s['key'][0] == 'road' else [] for s in monitor.stages]
    if (trip.get('route_monitor_policy') != monitor.policy or trip.get('expected_stages') != expected
            or trip.get('observed_stages') != expected or trip.get('required_lane_sequences') != lanes
            or trip.get('semantic_violation') is not None or trip.get('exit_confirmed') is not True):
        raise ValueError('semantic route completion mismatch')
    evidence = trip.get('lane_obligation_evidence', [])
    counts = trip.get('lane_obligation_counts', [])
    if len(evidence) != len(lanes) or counts != [len(s) for s in lanes]:
        raise ValueError('missing lane-change evidence')
    for stage, required, samples in zip(expected, lanes, evidence):
        if [s['lane_id'] for s in samples] != required or any(s['road_id'] != stage[1] for s in samples):
            raise ValueError('lane-change evidence mismatch')
