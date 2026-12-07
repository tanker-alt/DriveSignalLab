"""Cached, event-triggered recovery on existing directed lane connections."""
from collections import deque
from heapq import heappop, heappush


class RecoveryPlanner:
    def __init__(self, graph, movements=(), boundary_roads=None, lateral_exclusions=()):
        self._restricted_exits = (None if boundary_roads is None else
                                  {lane for lane in graph.exits if lane[0] in boundary_roads})
        self.graph = graph
        self.turns = {
            (m['road'], m['lane'], m['target_road'], m['target_lane']): m['movement'].capitalize()
            for m in movements
        }
        self.cache = {}
        self.exit_paths = {}
        self.taper_exclusions = frozenset(lateral_exclusions)
        self.edges = {k: set(v) for k, v in graph.edges.items()}
        self.lateral = {}
        # Sample legal change locations once. Do not add junction, opposing,
        # or solid-line transitions. Runtime still checks actual free gaps.
        for lane, (first, last) in getattr(graph, 'segments', {}).items():
            if first.is_junction or lane[0] in lateral_exclusions:
                continue
            sign = 1 if last.s > first.s else -1
            for distance in range(20, max(20, int(abs(last.s-first.s))-35), 5):
                wp = graph.map.get_waypoint_xodr(lane[0], lane[2], first.s+sign*distance)
                if wp is None or wp.is_junction:
                    continue
                for side, neighbor in (('Left', wp.get_left_lane()), ('Right', wp.get_right_lane())):
                    if neighbor is None or neighbor.is_junction or str(wp.lane_change) not in (side, 'Both'):
                        continue
                    target = (neighbor.road_id, neighbor.section_id, neighbor.lane_id)
                    a, b = wp.transform.get_forward_vector(), neighbor.transform.get_forward_vector()
                    if target not in graph.segments or target[:2] != lane[:2] or a.x*b.x+a.y*b.y < .99:
                        continue
                    self.edges[lane].add(target)
                    self.lateral.setdefault((lane, target), []).append(wp.s)

    @classmethod
    def for_design(cls, graph, design):
        boundary = None
        exclusions = set()
        if design['config'].get('type') == 'heterogeneous':
            connected = {s[key] for s in design['seams'] for key in ('road_a', 'road_b')}
            boundary = {road for j in design['junctions'] for road in j['arms'].values()} - connected
            exclusions = {s['connector_road'] for s in design['seams'] if s['lanes_a'] != s['lanes_b']}
        return cls(graph, design['movements'], boundary, exclusions)

    @property
    def exits(self):
        return self.graph.exits if self._restricted_exits is None else self._restricted_exits

    def unverified_boundary_room(self, waypoint, monitor):
        lane = (waypoint.road_id, waypoint.section_id, waypoint.lane_id)
        if lane not in self.exits or waypoint.is_junction:
            return None
        if tuple(monitor.expected[-1]) == (lane[0], lane[2]) and not monitor.violation:
            return None
        return abs(self.graph.segments[lane][1].s - waypoint.s)

    def missed_taper_window(self, waypoint, monitor, speed_mps):
        if not self.taper_exclusions or monitor.stage_index < 0:
            return False
        from .lane_task_path import CHANGE_LENGTH_M, CHANGE_TAIL_M
        index = monitor.stage_index
        stages = monitor.stages
        stage = stages[index]
        if index+1 >= len(stages) or stage['key'] != ('road', waypoint.road_id):
            return False
        kind, road = stages[index+1]['key']
        expected = stage['lanes'][-1]
        if kind != 'road' or road not in self.taper_exclusions or waypoint.lane_id == expected:
            return False
        lane = (waypoint.road_id, waypoint.section_id, waypoint.lane_id)
        segments = self.graph.segments.get(lane)
        if segments is None or all(target[0] != road for target in self.graph.edges[lane]):
            return False
        # Reserve room for the next legal change plus one retry at the current speed.
        moves = abs(waypoint.lane_id-expected)
        minimum = 20 if speed_mps <= 4. else CHANGE_LENGTH_M + CHANGE_TAIL_M
        remaining = abs(segments[1].s-waypoint.s)
        return remaining <= moves*minimum + max(8., 3.*speed_mps)

    def path(self, source, destination):
        cache_key = (source, destination)
        if cache_key not in self.cache:
            parents = {source: None}
            queue = deque([source])
            while queue and destination not in parents:
                current = queue.popleft()
                for nxt in sorted(self.edges.get(current, ())):
                    if nxt not in parents:
                        parents[nxt] = current
                        queue.append(nxt)
            path = None
            if destination in parents:
                path = []
                cursor = destination
                while cursor is not None:
                    path.append(cursor)
                    cursor = parents[cursor]
                path.reverse()
            self.cache[cache_key] = path
        return self.cache[cache_key]

    def feasible_segments(self, waypoint, target, destination_s, keep_approach_lane=False):
        """Search using reachable station, not just a cached lane-node path.

        An earlier entry on a directed lane dominates a later one: it can use
        every downstream legal change station available to the later entry.
        This allows alternative paths when the first BFS path cannot execute.
        """
        from ..route_adapter.route_topology import key
        from .lane_task_path import CHANGE_LENGTH_M, CHANGE_TAIL_M, adjacent_path
        source = key(waypoint)
        queue = deque([(source, waypoint.s, [])])
        earliest = {}
        while queue:
            lane, entry, prefix = queue.popleft()
            first, last = self.graph.segments[lane]
            sign = 1 if last.s > first.s else -1
            if lane in earliest and sign*(entry-earliest[lane]) >= -1e-6:
                continue
            earliest[lane] = entry
            if lane == target and sign*(destination_s-entry) >= 0:
                return prefix+[(lane, entry, destination_s)]
            for nxt in sorted(self.edges.get(lane, ())):
                stations = self.lateral.get((lane, nxt))
                if stations:
                    if keep_approach_lane and lane == source:
                        continue
                    choices = [station for station in stations if sign*(station-entry) >= 20]
                    if not choices:
                        continue
                    end = min(choices, key=lambda station: sign*(station-entry))
                    next_entry = end
                else:
                    end = last.s
                    next_entry = self.graph.segments[nxt][0].s
                if sign*(end-entry) >= 0:
                    queue.append((nxt, next_entry, prefix+[(lane, entry, end)]))
        return None

    def route(self, waypoint, destination, keep_approach_lane=False):
        from ..route_adapter.route_topology import point
        target = (destination['road_id'], destination.get('section_id', 0), destination['lane_id'])
        targets = [target] + sorted(k for k in self.exits
                                    if k[0] == target[0] and k[2]*target[2] > 0 and k != target)
        for exit_lane in targets:
            segments = self.feasible_segments(waypoint, exit_lane, destination['s'], keep_approach_lane)
            if not segments:
                continue
            points = []
            for lane, entry, end in segments:
                sign = 1 if end >= entry else -1
                stations = [entry+sign*i for i in range(int(abs(end-entry))+1)]
                if abs(stations[-1]-end) > 1e-6:
                    stations.append(end)
                for station in stations:
                    wp = self.graph.map.get_waypoint_xodr(lane[0], lane[2], station)
                    if wp is None:
                        break
                    points.append(point(wp))
                else:
                    continue
                break
            else:
                if len(points) > 2:
                    return points
        return None


    def lane_preserving_turns(self, monitor):
        # Turn commands follow the live directed lane instead of having TM
        # reproject dense XYZ guidance around a junction.
        stages = monitor.stages
        moves = []
        for index, stage in enumerate(stages):
            if stage['key'][0] == 'road':
                if len(stage['lanes']) != 1:
                    return None
                continue
            if index == 0 or index == len(stages) - 1:
                return None
            source = stages[index - 1]
            target = stages[index + 1]
            movement = self.turns.get((source['key'][1], source['lanes'][-1],
                                       target['key'][1], target['lanes'][0]))
            if movement is None:
                return None
            moves.append(movement)
        return moves


    def nearest_exit(self, waypoint):
        """Choose a reachable boundary via directed, lane-preserving links."""
        from ..route_adapter.route_topology import key, point
        source = key(waypoint)
        if source not in self.graph.segments:
            return None
        if source not in self.exit_paths:
            queue = [(0.0, source, ())]
            visited = set()
            self.exit_paths[source] = ()
            while queue:
                distance, lane, prefix = heappop(queue)
                if lane in visited:
                    continue
                visited.add(lane)
                first, last = self.graph.segments[lane]
                path = prefix + (lane,)
                if lane in self.exits and not first.is_junction:
                    self.exit_paths[source] = path
                    break
                for successor in sorted(self.graph.edges[lane]):
                    start, end = self.graph.segments[successor]
                    heappush(queue, (distance + abs(end.s-start.s), successor, path))
        path = self.exit_paths[source]
        if not path:
            segments = self.exit_with_lane_changes(waypoint)
            if not segments:
                return None
        else:
            segments = [(lane, waypoint.s if index == 0 else self.graph.segments[lane][0].s,
                         self.graph.segments[lane][1].s) for index, lane in enumerate(path)]
        points = []
        exit_plane = None
        for index, (lane, entry, end) in enumerate(segments):
            length = abs(end-entry)
            sign = 1 if end >= entry else -1
            stations = [entry+sign*i for i in range(int(length)+1)]
            if abs(stations[-1]-end) > 1e-6:
                stations.append(end)
            if index == len(segments)-1:
                if length < 1.0:
                    return None
                plane_s = end-sign*min(30.0, length-0.5)
                plane = self.graph.map.get_waypoint_xodr(lane[0], lane[2], plane_s)
                if plane is None or key(plane) != lane:
                    return None
                exit_plane = point(plane)
            for station in stations:
                wp = self.graph.map.get_waypoint_xodr(lane[0], lane[2], station)
                if wp is None or key(wp) != lane:
                    return None
                points.append(point(wp))
        return (points, exit_plane) if len(points) > 2 else None


    def exit_with_lane_changes(self, waypoint):
        """Search legal lateral options only when following the current lane cannot exit."""
        from ..route_adapter.route_topology import key
        from .lane_task_path import CHANGE_LENGTH_M, CHANGE_TAIL_M, adjacent_path
        source = key(waypoint)
        queue = [(0.0, source, waypoint.s, ())]
        visited = set()
        while queue:
            distance, lane, entry, prefix = heappop(queue)
            state = (lane, entry)
            if state in visited:
                continue
            visited.add(state)
            first, last = self.graph.segments[lane]
            sign = 1 if last.s > first.s else -1
            if lane in self.exits and not first.is_junction:
                if abs(last.s-entry) >= 1:
                    return prefix+((lane, entry, last.s),)
                continue
            for target in sorted(self.edges[lane]):
                stations = self.lateral.get((lane, target))
                if stations:
                    required_span = CHANGE_LENGTH_M + CHANGE_TAIL_M
                    neighbor_last = self.graph.segments[target][1].s
                    candidates = [x for x in stations if sign*(x-entry) >= 10
                                  and sign*(last.s-x) >= required_span
                                  and sign*(neighbor_last-x) >= required_span]
                    if not candidates:
                        continue
                    start = min(candidates, key=lambda x: sign*(x-entry))
                    station = self.graph.map.get_waypoint_xodr(lane[0], lane[2], start)
                    if station is None:
                        continue
                    import carla
                    if adjacent_path(station, target[2], carla) is None:
                        continue
                    end = start+sign*CHANGE_LENGTH_M
                    next_entry = end
                else:
                    end = last.s
                    next_entry = self.graph.segments[target][0].s
                span = sign*(end-entry)
                if span >= 0:
                    heappush(queue, (distance+span, target, next_entry, prefix+((lane, entry, end),)))
        return None


def evacuate(record, waypoint, planner, tm, now, log, carla, junctions, trigger):
    from .semantic_progress import SemanticProgress
    if waypoint is None or waypoint.is_junction:
        return False
    monitor = record['progress']
    location = record['frame_sample']['location']
    result = planner.nearest_exit(waypoint)
    vehicle = record['row']['vehicle_id']
    if result is None:
        log.event(now, 'legal_exit_unreachable', vehicle_id=vehicle, trigger=trigger,
                  road_id=waypoint.road_id, lane_id=waypoint.lane_id, station_m=waypoint.s)
        return False
    points, exit_plane = result
    replacement = SemanticProgress(points, exit_buffer_m=0, junction_by_road=junctions,
                                   exit_contract=exit_plane)
    actions = planner.lane_preserving_turns(replacement)
    if actions is None:
        tm.set_route(record['actor'], [])
        tm.set_path(record['actor'], [carla.Location(x=p['x'], y=p['y'], z=p['z'])
                                    for i, p in enumerate(points) if i % 3 == 0 or i == len(points)-1])
    else:
        tm.set_path(record['actor'], [], False)
        tm.set_route(record['actor'], actions)
    record.setdefault('original_exit_contract', dict(monitor.exit_contract))
    if 'diversion' in record:
        record.setdefault('diversion_history', []).append(dict(
            assigned=record['diversion'], superseded_s=now,
            diagnostic=monitor.last_diagnostic, evidence=monitor.evidence()))
    record['diversion'] = dict(trigger=trigger, source=dict(x=location.x, y=location.y, z=location.z),
                                source_lane=[waypoint.road_id, waypoint.section_id, waypoint.lane_id],
                                source_s=waypoint.s, exit_plane=exit_plane, tm_turns=actions)
    record['progress'] = replacement
    record['speed_reason'] = 'legal_exit_resume'
    clear_lane_claim(record)
    log.event(now, 'legal_exit_assigned', vehicle_id=vehicle, **record['diversion'])
    return True


def clear_lane_claim(record):
    for name in ('next_gap_check_s', 'lane_change_request', 'lane_change_intent',
                 'lane_change_wait_started', 'lane_change_waiting', 'lane_change_timeout',
                 'gap_assist_request', 'lane_change_speed_limited', 'wait_reported',
                 'early_gap_plan', 'lane_task_rank', 'lane_change_blocker', 'lane_change_state',
                 'lane_change_ready'):
        record.pop(name, None)
    record['lane_change_reservation_state'] = 'aborted'



def recover(record, waypoint, planner, tm, now, log, carla, junctions, stagnation=False, early=False):
    from .semantic_progress import SemanticProgress
    if waypoint is None or waypoint.is_junction:
        return False
    monitor = record['progress']
    if stagnation or (not early and monitor.violation != 'unexpected_road_or_junction'):
        return False
    if now < record.get('replan_after', -1) or record.get('replan_attempts', 0) >= 3:
        return False
    destination = record.setdefault('original_destination', dict(monitor.points[-1]))
    points = planner.route(waypoint, destination, keep_approach_lane=early)
    vehicle = record['row']['vehicle_id']
    if early:
        # The escape must leave this approach in its current lane.
        for point in points or ():
            if point['road_id'] != waypoint.road_id:
                break
            if point['lane_id'] != waypoint.lane_id:
                points = None
                break
        if not points:
            log.event(now, 'early_exit_unavailable', vehicle_id=vehicle,
                      road_id=waypoint.road_id, station_m=waypoint.s)
            return False
    record['replan_after'] = now+10
    record['replan_attempts'] = record.get('replan_attempts', 0)+1
    if not points:
        log.event(now, 'route_replan_unreachable', vehicle_id=vehicle,
                  destination=destination, attempt=record['replan_attempts'], trigger='early_exit' if early else 'deviation')
        return False
    contract = record.setdefault('original_exit_contract',
        dict(getattr(monitor, 'exit_contract', monitor.points[monitor.exit_index])))
    # Replanning changes guidance, never the accepted exit road or lane.
    if (points[-1]['road_id'], points[-1]['lane_id']) != (contract['road_id'], contract['lane_id']):
        log.event(now, 'route_replan_exit_mismatch', vehicle_id=vehicle)
        return False
    replacement = SemanticProgress(points, exit_buffer_m=0, junction_by_road=junctions,
                                   exit_contract=contract)
    tm.set_route(record['actor'], [])
    tm.set_path(record['actor'], [carla.Location(x=p['x'], y=p['y'], z=p['z'])
                                for i, p in enumerate(points) if i % 3 == 0 or i == len(points)-1])
    record.setdefault('replan_history', []).append(dict(time=now, diagnostic=monitor.last_diagnostic, early=early,
                                                       evidence=monitor.evidence()))
    record['progress'] = replacement
    record['speed_reason'] = 'replan_resume'
    clear_lane_claim(record)
    log.event(now, 'route_replanned', vehicle_id=vehicle, destination=destination, actual_destination=points[-1],
              attempt=record['replan_attempts'], point_count=len(points),
              trigger='early_exit' if early else 'deviation')
    return True
