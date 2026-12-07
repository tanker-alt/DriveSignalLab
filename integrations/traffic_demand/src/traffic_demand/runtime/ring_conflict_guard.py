"""Reserve conflicting ring movements until their swept paths have cleared."""
import math
from collections import defaultdict
import xml.etree.ElementTree as ET
from itertools import combinations
from .frame_state import bounds


class RingConflictGuard:
    def __init__(self, rings, road_map):
        self.movements = {}
        self.ring_roads = {}
        self.conflicts = {}
        self.conflict_end = {}
        self.held = {}
        self.held_movements = {}
        self.admitted = {}
        self.committed = {}
        if not rings:
            self.lengths = {}
            return
        self.lengths = {int(r.attrib['id']): float(r.attrib['length'])
                        for r in ET.fromstring(road_map.to_opendrive()).findall('road')}
        lines = {}
        for ring in rings:
            circular_roads = set(ring['ring_roads'])
            self.ring_roads.update((road, ring['cell_id']) for road in circular_roads)
            for movement in ring['connections']:
                key = (movement['road'], movement['lane'])
                path, junction = self.connector(road_map, key)
                self.movements[key] = dict(movement, junction=junction,
                                           circulating=movement['source'] in circular_roads)
                self.conflicts[key] = set()
                lines[key] = path
        for (a, first), (b, second) in combinations(self.movements.items(), 2):
            if first['junction'] != second['junction']:
                continue
            contacts = [(sa, sb) for x, y, sa in lines[a] for u, v, sb in lines[b]
                        if (x-u)**2 + (y-v)**2 < 2.6**2]
            if contacts:
                self.conflicts[a].add(b)
                self.conflicts[b].add(a)
                self.conflict_end[a, b] = max(sa for sa, _ in contacts)
                self.conflict_end[b, a] = max(sb for _, sb in contacts)

    def connector(self, road_map, key):
        length = self.lengths[key[0]]
        steps = max(1, math.ceil(length * 2))
        waypoints = [road_map.get_waypoint_xodr(*key, min(length - .001, max(.001, length*i/steps)))
                     for i in range(steps + 1)]
        waypoints = [w for w in waypoints if w is not None]
        if not waypoints:
            raise ValueError('Cannot sample roundabout connector {}'.format(key))
        points = []
        for waypoint in waypoints:
            position = waypoint.transform.location
            station = waypoint.s if key[1] < 0 else length - waypoint.s
            points.append((position.x, position.y, station))
        return points, waypoints[len(waypoints)//2].junction_id

    def approach(self, record):
        stop = record.get('signal_wait')
        if stop is None or stop['front_to_stop_m'] < -max(24., record.get('last_speed_mps', 0.)**2 / 4. + 4.):
            return None
        progress = record['progress']
        index = progress.stage_index + 1
        if index <= 0 or index >= len(progress.stages):
            return None
        point = progress.points[progress.stages[index]['first']]
        key = (point['road_id'], point['lane_id'])
        movement = self.movements.get(key)
        if movement and record['last_lane'] == (movement['source'], movement['source_lane']):
            return key
        return None

    def occupies(self, record, key):
        waypoint = record.get('frame_waypoint')
        if waypoint is None:
            return True
        movement = self.movements[key]
        if waypoint.road_id == movement['source'] or (waypoint.is_junction and waypoint.junction_id == movement['junction']):
            return True
        if waypoint.road_id != movement['target']:
            return False
        offset = waypoint.s if movement['target_lane'] < 0 else self.lengths[waypoint.road_id] - waypoint.s
        return offset < max(5., bounds(record).extent.x + .8)

    def blocks_conflict(self, record, current, other):
        waypoint = record.get('frame_waypoint')
        if waypoint is None:
            return True
        lane = (waypoint.road_id, waypoint.lane_id)
        rear_margin = bounds(record).extent.x + .8
        if lane == current:
            station = waypoint.s if lane[1] < 0 else self.lengths[lane[0]] - waypoint.s
            return station <= self.conflict_end[current, other] + rear_margin
        if lane == self.target_lane(current):
            station = waypoint.s if lane[1] < 0 else self.lengths[lane[0]] - waypoint.s
            return station < rear_margin
        return True

    def target_lane(self, key):
        movement = self.movements[key]
        return (movement['target'], movement['target_lane'])

    def room_in_target(self, active):
        nearest_rear = {}
        for aid, record in active.items():
            waypoint = record.get('frame_waypoint')
            if waypoint is None:
                continue
            lane = (waypoint.road_id, waypoint.lane_id)
            if waypoint.road_id not in self.lengths or waypoint.is_junction:
                continue
            station = waypoint.s if waypoint.lane_id < 0 else self.lengths[waypoint.road_id] - waypoint.s
            rear = station - bounds(record).extent.x
            lead = nearest_rear.get(lane)
            if lead is None or rear < lead[0]:
                nearest_rear[lane] = (rear, aid)
        return nearest_rear

    def has_circulating_room(self, target, receiving, nearest_rear, required_gap):
        """Keep receiving space for a circulating vehicle on each ring lane."""
        ring_id = self.ring_roads.get(target[0])
        if ring_id is None:
            return True
        for road, group in self.ring_roads.items():
            other = (road, target[1])
            if group == ring_id and other != target and other not in receiving:
                if nearest_rear.get(other, (math.inf, None))[0] >= required_gap:
                    return True
        return False

    def update(self, active, now, log):
        self.committed = {aid: key for aid, key in self.committed.items()
                          if aid in active and self.occupies(active[aid], key)}
        requests_by_approach = {}
        held = {}
        held_movements = {}
        for aid, record in active.items():
            if aid in self.committed or 'crossed_tick' in record:
                continue
            current = record.get('last_lane')
            if current in self.movements:
                self.committed[aid] = current
                if self.admitted.get(aid) != current:
                    log.event(now, 'roundabout_unreserved_connector_entry',
                              vehicle_id=record['row']['vehicle_id'], connector=list(current))
                continue
            key = self.approach(record)
            if key is None:
                previous = self.held_movements.get(aid)
                if previous is not None:
                    source = self.movements[previous]['source']
                    if current is None or current[0] == source:
                        held[aid] = self.held[aid]
                        held_movements[aid] = previous
                continue
            stop = record['signal_wait']
            signed = stop['front_to_stop_m']
            previous_grant = self.admitted.get(aid) == key
            if signed >= 0 and previous_grant:
                self.committed[aid] = key
            elif stop['state'] in ('Green', 'Yellow'):
                # A bumper can cross the stop line while the vehicle is still
                # several metres upstream of the connector.
                eta = max(0., -signed) / max(3., record['last_speed_mps'])
                vehicle_id = record['row']['vehicle_id']
                approach_lane = record['last_lane']
                request = (not previous_grant, not self.movements[key]['circulating'],
                           eta, vehicle_id, aid, key)
                # Only the physical queue head can reserve the receiving lane.
                # A faster follower can otherwise reserve a different movement
                # and prevent the vehicle ahead from clearing the approach.
                rank = (-signed, vehicle_id)
                current_request = requests_by_approach.get(approach_lane)
                if current_request is None or rank < current_request[0]:
                    requests_by_approach[approach_lane] = (rank, request)
            elif signed >= 0:
                held[aid] = None
                held_movements[aid] = key

        occupied = defaultdict(list)
        for aid, key in self.committed.items():
            occupied[key].append(aid)
        receiving = {self.target_lane(key): aid for aid, key in self.committed.items()}
        nearest_rear = self.room_in_target(active)
        admitted_key = {}
        requests = [request for _, request in requests_by_approach.values()]
        for _, _, _, _, aid, key in sorted(requests):
            blocker = next((actor_id for conflict in sorted(self.conflicts[key])
                            for actor_id in occupied.get(conflict, ())
                            if actor_id not in self.committed
                            or self.blocks_conflict(active[actor_id], conflict, key)), None)
            target = self.target_lane(key)
            rear, lead = nearest_rear.get(target, (math.inf, None))
            required_gap = 2 * bounds(active[aid]).extent.x + 1.4
            reason = 'intersecting_paths'
            if blocker is None and target in receiving:
                blocker = receiving[target]
                reason = 'reserved_receiving_space'
            if blocker is None and rear < required_gap:
                blocker = lead
                reason = 'occupied_receiving_space'
            ring_full = (blocker is None and not self.movements[key]['circulating']
                         and not self.has_circulating_room(target, receiving, nearest_rear, required_gap))
            if blocker is None and not ring_full:
                occupied[key].append(aid)
                receiving[target] = aid
                admitted_key[aid] = key
                if aid in self.held or active[aid]['signal_wait']['front_to_stop_m'] >= 0:
                    log.event(now, 'roundabout_conflict_grant', vehicle_id=active[aid]['row']['vehicle_id'],
                              connector=list(key), front_to_stop_m=active[aid]['signal_wait']['front_to_stop_m'])
                continue
            held[aid] = blocker
            held_movements[aid] = key
            if aid not in self.held:
                log.event(now, 'roundabout_conflict_yield', vehicle_id=active[aid]['row']['vehicle_id'],
                          blocker_vehicle_id=active[blocker]['row']['vehicle_id'] if blocker is not None else None,
                          connector=list(key), reason='ring_storage_limit' if ring_full else reason)
        for aid in self.held.keys() - held.keys():
            if aid in active:
                log.event(now, 'roundabout_conflict_release', vehicle_id=active[aid]['row']['vehicle_id'])
        self.admitted = admitted_key
        self.held = held
        self.held_movements = held_movements
