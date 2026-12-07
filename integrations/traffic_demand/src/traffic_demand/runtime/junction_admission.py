"""Admission to ordinary signalized junctions from directed OpenDRIVE lanes."""
from collections import defaultdict
from itertools import combinations
import math

from .frame_state import bounds


def lane_key(waypoint):
    return waypoint.road_id, waypoint.section_id, waypoint.lane_id


class JunctionAdmission:
    def __init__(self, graph, signals, excluded_junctions=()):
        self.graph = graph
        self.movements = {}
        self.approaches = defaultdict(list)
        self.receiving_lanes = set()
        self.committed = {}
        self.granted = {}
        self.held = {}
        self.conflict_end = {}
        self.exit_lengths = {}
        incoming = defaultdict(list)
        for lane, successors in graph.edges.items():
            if not graph.segments[lane][0].is_junction:
                for successor in successors:
                    incoming[successor].append(lane)
        geometry = defaultdict(dict)
        for lane, entries in incoming.items():
            start, end = graph.segments[lane]
            exits = graph.edges[lane]
            if (not start.is_junction or start.junction_id in excluded_junctions
                    or len(entries) != 1 or len(exits) != 1):
                continue
            source, target = entries[0], next(iter(exits))
            if (source[0], source[2]) not in signals.stops or graph.segments[target][0].is_junction:
                continue
            distance = abs(end.s - start.s)
            steps = max(1, math.ceil(distance / .75))
            points = [graph.map.get_waypoint_xodr(lane[0], lane[2], start.s + (end.s-start.s)*i/steps)
                      for i in range(steps+1)]
            if any(point is None or lane_key(point) != lane for point in points):
                continue
            geometry[start.junction_id][lane] = [
                (point.transform.location, abs(point.s-start.s)) for point in points]
            self.movements[lane] = (source, target, start.junction_id)
            self.approaches[source].append(lane)
            self.receiving_lanes.add(target)
            exit_start, exit_end = graph.segments[target]
            self.exit_lengths[target] = abs(exit_end.s-exit_start.s)
        self.conflicts = {lane:set() for lane in self.movements}
        for paths in geometry.values():
            for a, b in combinations(paths, 2):
                overlap = [(s,t) for p,s in paths[a] for q,t in paths[b]
                           if (p.x-q.x)**2 + (p.y-q.y)**2 < 2.7**2 and abs(p.z-q.z) < 2.]
                if self.movements[a][1] == self.movements[b][1]:
                    overlap.append((paths[a][-1][1], paths[b][-1][1]))
                if not overlap:
                    continue
                self.conflicts[a].add(b)
                self.conflicts[b].add(a)
                self.conflict_end[a,b] = max(s for s,_ in overlap)
                self.conflict_end[b,a] = max(t for _,t in overlap)

    def movement_for(self, record, lane):
        candidates = self.approaches[lane]
        progress = record['progress']
        next_stage = progress.stage_index + 1
        if 0 < next_stage < len(progress.stages):
            point = progress.points[progress.stages[next_stage]['first']]
            desired = point['road_id'], point.get('section_id', 0), point['lane_id']
            if desired in candidates:
                return desired
        return candidates[0] if len(candidates) == 1 else None

    def occupied_station(self, record, movement):
        waypoint = record.get('frame_waypoint')
        if waypoint is None:
            return None
        lane = lane_key(waypoint)
        if lane == movement:
            return abs(waypoint.s - self.graph.segments[lane][0].s)
        if lane == self.movements[movement][1]:
            start, end = self.graph.segments[movement]
            return abs(end.s-start.s) + abs(waypoint.s-self.graph.segments[lane][0].s)
        return None

    def relevant_blocker(self, movement, candidate, active, occupied, committed, distance):
        for other_movement in sorted(self.conflicts[movement] | {movement}):
            for actor_id in occupied[other_movement]:
                if actor_id not in committed:
                    return actor_id
                other = active[actor_id]
                station = self.occupied_station(other, other_movement)
                if station is None:
                    return actor_id
                rear = station - bounds(other).extent.x
                if other_movement == movement:
                    approach_speed = candidate['last_speed_mps']
                    stopping_distance = approach_speed*.5 + approach_speed**2/5.
                    # Conservative lower bound. The stop plane can be upstream
                    # of the connector, so omit that extra distance here.
                    if rear + distance < max(3., stopping_distance + 1.5):
                        return actor_id
                elif rear < self.conflict_end[other_movement,movement] + 1.5:
                    return actor_id
        return None

    def update(self, active, now, log):
        occupied = defaultdict(list)
        receiving = defaultdict(list)
        rear = {}
        heads = {}
        unknown_junctions = set()
        committed = {}
        for actor_id, record in active.items():
            record.pop('junction_admission_hold', None)
            record.pop('junction_movement', None)
            waypoint = record.get('frame_waypoint')
            previous = self.committed.get(actor_id)
            if 'crossed_tick' in record:
                continue
            if waypoint is None:
                if previous is not None:
                    committed[actor_id] = previous
                continue
            lane = lane_key(waypoint)
            half_length = bounds(record).extent.x
            station = abs(waypoint.s - self.graph.segments[lane][0].s) if lane in self.receiving_lanes else None
            if station is not None:
                for occupied_lane in (record.get('sweep_occupancy') or {}).get('lanes', (lane[2],)):
                    key = lane[:2] + (occupied_lane,)
                    if station-half_length < rear.get(key, (math.inf, None))[0]:
                        rear[key] = (station-half_length, actor_id)
            stop = record.get('signal_wait') or {}
            if lane in self.movements:
                committed[actor_id] = lane
            elif previous is not None and (
                    waypoint.is_junction or lane == self.movements[previous][0]
                    or lane == self.movements[previous][1] and station <= half_length + 1.5):
                committed[actor_id] = previous
            elif waypoint.is_junction:
                unknown_junctions.add(waypoint.junction_id)
            elif stop and lane in self.approaches:
                distance = -stop['front_to_stop_m']
                movement = self.movement_for(record, lane)
                if movement is None:
                    continue
                if distance <= 0:
                    committed[actor_id] = movement
                elif distance <= max(24., record['last_speed_mps']**2 / 4. + 5.):
                    rank = (distance, record['row']['vehicle_id'])
                    if lane not in heads or rank < heads[lane][0]:
                        heads[lane] = rank, actor_id, movement
        self.committed = committed
        for actor_id, movement in committed.items():
            occupied[movement].append(actor_id)
            target = self.movements[movement][1]
            waypoint = active[actor_id].get('frame_waypoint')
            if waypoint is None or lane_key(waypoint) != target:
                receiving[target].append(actor_id)
            active[actor_id]['junction_movement'] = movement

        granted = {}
        held = {}
        requests = sorted(heads.values(), key=lambda request: (
            not (request[0][0] <= 6. and self.granted.get(request[1]) == request[2]), request[0],
        ))
        for (distance, vehicle_id), actor_id, movement in requests:
            record = active[actor_id]
            stop = record['signal_wait']
            if record.get('external_control') or stop['state'] == 'Red':
                continue
            _, target, junction = self.movements[movement]
            blocker = self.relevant_blocker(movement, record, active, occupied, committed, distance)
            reason = 'crossing_path_occupied'
            free, rear_actor = rear.get(target, (math.inf, None))
            storage = min(free, self.exit_lengths[target])
            reserved = sum(2*bounds(active[aid]).extent.x + 1.4 for aid in receiving[target])
            storage_available = storage >= reserved + 2*bounds(record).extent.x + 1.4
            if blocker is None and not storage_available:
                blocker = rear_actor if rear_actor is not None else next(iter(receiving[target]), None)
                reason = 'exit_lane_full' if rear_actor is not None else 'exit_lane_reserved'
            if blocker is None and junction not in unknown_junctions and storage_available:
                granted[actor_id] = movement
                occupied[movement].append(actor_id)
                receiving[target].append(actor_id)
            else:
                detail = (reason if blocker is not None or not storage_available
                          else 'unresolved_connector_occupancy', blocker)
                held[actor_id] = detail
                record['junction_admission_hold'] = dict(distance_m=distance, reason=detail[0],
                    blocker_id=active[blocker]['row']['vehicle_id'] if blocker is not None else None)
                if self.held.get(actor_id) != detail:
                    log.event(now, 'junction_admission_yield', vehicle_id=vehicle_id,
                              connector=movement, **record['junction_admission_hold'])
        for actor_id in self.held.keys() - held.keys():
            if actor_id in active:
                log.event(now, 'junction_admission_release', vehicle_id=active[actor_id]['row']['vehicle_id'])
        self.granted, self.held = granted, held

    def independent_paths(self, record, other):
        first, second = record.get('junction_movement'), other.get('junction_movement')
        return (first in self.movements and second in self.movements and
                first != second and
                self.movements[first][2] == self.movements[second][2] and
                second not in self.conflicts[first] and
                record['last_lane'] != other['last_lane'])
