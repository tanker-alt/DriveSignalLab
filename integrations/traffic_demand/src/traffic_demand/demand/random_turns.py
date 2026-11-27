"""Offline boundary trips with per-junction sampling and explicit lane changes.

This experimental catalog is separate from the no-lane-change baseline.
"""
import math
import random
from collections import Counter, defaultdict, deque
from traffic_demand.demand.config import digest, boundary_id


def change_lanes(road_map, current, target_lane, length, points, changes):
    """Append same-direction adjacent changes before the next junction or taper."""
    import carla
    from traffic_demand.route_adapter.route_topology import point

    while current.lane_id != target_lane:
        old = current.lane_id
        new = old + (1 if target_lane > old else -1)
        if old * new <= 0:
            raise ValueError('opposing lane change')
        direction = 1 if old < 0 else -1
        road, station = current.road_id, current.s
        steps = math.ceil(length)
        for n in range(steps+1):
            position = station + direction*n*length/steps
            a = road_map.get_waypoint_xodr(road, old, position)
            b = road_map.get_waypoint_xodr(road, new, position)
            if not a or not b or a.is_junction or b.is_junction:
                raise ValueError('lane change leaves approach')
            side = 'Left' if abs(new) < abs(old) else 'Right'
            neighbor = a.get_left_lane() if side == 'Left' else a.get_right_lane()
            if not neighbor or neighbor.lane_id != new or b.lane_type != carla.LaneType.Driving:
                raise ValueError('nonadjacent lane change')
            f, g = a.transform.get_forward_vector(), b.transform.get_forward_vector()
            if f.x*g.x+f.y*g.y < .99 or not int(a.lane_change) & int(getattr(carla.LaneChange, side)):
                raise ValueError('lane change not permitted')
            t = n/steps
            blend = 10*t**3-15*t**4+6*t**5
            row = point(a if blend < .5 else b)
            for axis in ('x','y','z'):
                row[axis] = (1-blend)*getattr(a.transform.location,axis)+blend*getattr(b.transform.location,axis)
            points.append(row)
        changes.append(dict(road_id=road, from_lane=old, to_lane=new,
                            start_s=station, end_s=station+direction*length))
        current = b
    return current


def route_geometry(road_map, design, selected, lane_change_m=35., origin_lane=None):
    from traffic_demand.route_adapter.continuous_route_planner import follow
    from traffic_demand.route_adapter.route_topology import point

    points, changes = [], []
    current = road_map.get_waypoint_xodr(selected[0]['road'], selected[0]['lane'] if origin_lane is None else origin_lane, 25.)
    if current is None:
        raise ValueError('missing start lane')
    first = point(current)
    mixed = design['config'].get('type') == 'heterogeneous'
    if mixed:
        parts = {j['id']:set(j.get('opendrive_junction_ids', [j['id']])) for j in design['junctions']}
        lengths = {road:length for j in design['junctions'] for road,length in zip(j['roads'],j['lengths'])}
        seams = {road:seam for seam in design['seams'] for road in (seam['road_a'],seam['road_b'])}
    for i, move in enumerate(selected):
        if current.road_id != move['road']:
            raise ValueError('movement does not match approach')
        current = change_lanes(road_map, current, move['lane'], lane_change_m, points, changes)
        next_move = selected[i+1] if i+1 < len(selected) else None
        exit_road, exit_lane = move['target_road'], move['target_lane']
        if mixed:
            # Resolve the declared junction movement first, then merge onto
            # a through lane on the outgoing arm before any width transition.
            seam = seams.get(exit_road) if next_move else None
            out_s = lengths[exit_road]-25. if seam else 15.
            segment = follow(current, exit_road, exit_lane, out_s)
            crossed = {w.junction_id for w in segment if w.is_junction}
            allowed = parts[move['junction_id']]
            if not crossed or not crossed <= allowed or (len(allowed) == 1 and crossed != allowed):
                raise ValueError('unexpected junction in movement')
            points.extend(point(w) for w in segment)
            current = segment[-1]
            if seam:
                through = min(exit_lane, seam['through_lanes'])
                current = change_lanes(road_map, current, through, lane_change_m, points, changes)
                bridge = follow(current, next_move['road'], -through, 25.)
                if any(w.is_junction for w in bridge) or seam['connector_road'] not in {w.road_id for w in bridge}:
                    raise ValueError('wrong seam traversal')
                points.extend(point(w) for w in bridge)
                current = bridge[-1]
        else:
            target, lane, station = (next_move['road'], -exit_lane, 25.) if next_move else (exit_road, exit_lane, 15.)
            segment = follow(current, target, lane, station)
            if {w.junction_id for w in segment if w.is_junction} != {move['junction_id']}:
                raise ValueError('unexpected junction in segment')
            points.extend(point(w) for w in segment)
            current = segment[-1]
    # Drop duplicated splice samples; infer yaw from actual blended geometry.
    clean=[]
    for row in points:
        if clean and math.hypot(row['x']-clean[-1]['x'],row['y']-clean[-1]['y'])<1e-6:
            continue
        clean.append(row)
    for a,b in zip(clean,clean[1:]):
        a['yaw']=math.degrees(math.atan2(b['y']-a['y'],b['x']-a['x']))
    route_id='random_'+digest(selected if lane_change_m == 35 else [selected, lane_change_m])[:20]
    result = dict(route_id=route_id,origin=first['road_id'],lane=first['lane_id'],
        destination=current.road_id,destination_lane=current.lane_id,
        entry_id=boundary_id(first['road_id'],first['lane_id']),
        exit_id=boundary_id(current.road_id,current.lane_id,'exit'),
        movements=selected,lane_changes=changes,route=clean)
    if mixed:
        # Every approach and internal circulating stop line is upstream
        # of the first subsequent sample outside its lane.
        stop_stations = {(c['road_id'], lane):c['reference_s']
                         for c in design['signals'].values() for lane in c['incoming_lanes']}
        visits = []
        for a, b in zip(clean, clean[1:]):
            lane_key = a['road_id'], a['lane_id']
            station = stop_stations.get(lane_key)
            if station is None:
                continue
            if (b['road_id'], b['lane_id']) == lane_key and min(a['s'], b['s']) <= station < max(a['s'], b['s']):
                visits.append(list(lane_key))
        result['signal_lane_visits'] = visits
    if lane_change_m != 35:
        result['lane_change_m'] = lane_change_m
    return result


class RandomTurnPlanner:
    def __init__(self, road_map, design, graph=None, change_windows=None):
        from traffic_demand.route_adapter.route_topology import LaneGraph
        from traffic_demand.route_adapter.lane_changes import windows
        self.map,self.design=road_map,design
        self.graph = graph if graph is not None else LaneGraph(road_map)
        self.windows = windows(self.graph)['windows'] if change_windows is None else change_windows
        self.seams={}
        self.seam_details = {}
        mixed = design['config'].get('type') == 'heterogeneous'
        for seam in design['seams']:
            a,b=seam['road_a'],seam['road_b'];self.seams[a]=b;self.seams[b]=a
            if mixed:
                self.seam_details[a] = self.seam_details[b] = seam
        self.moves=defaultdict(list)
        for m in design['movements']:
            self.moves[m['road']].append(m)
        self.entries=sorted(r for r in self.moves if r not in self.seams)

    def feasible(self, road, lane, target_lane, lane_change_m=35.):
        # Supported baseline approaches travel in +s, starting at s=25.
        station=25.
        while lane != target_lane:
            nxt=lane+(1 if target_lane>lane else -1)
            if not any(w['road_id']==road and w['from_lane']==lane and w['to_lane']==nxt
                       and w['start_s']<=station and w['end_s']>=station+lane_change_m
                       for w in self.windows):
                return False
            lane=nxt;station+=lane_change_m
        return True

    def continuation(self, move):
        target = move['target_road']
        seam = self.seam_details.get(target)
        lane = move['target_lane']
        through = min(lane, seam['through_lanes']) if seam else lane
        return self.seams[target], -through

    def boundary_catalog(self):
        """Choose a shortest legal movement itinerary per reachable lane pair."""
        routes = []
        for origin, _, origin_lane in self.graph.entries:
            if origin not in self.entries:
                continue
            pending = deque([(origin, origin_lane, ())])
            seen = {(origin, origin_lane)}
            exits = set()
            while pending:
                road, lane, previous = pending.popleft()
                for move in self.moves[road]:
                    if not self.feasible(road, lane, move['lane']):
                        continue
                    selected = previous + (move,)
                    destination, exit_lane = move['target_road'], move['target_lane']
                    if destination in self.seams:
                        successor = self.continuation(move)
                        if successor not in seen:
                            seen.add(successor)
                            pending.append((*successor, selected))
                        continue
                    if (destination, exit_lane) in exits:
                        continue
                    exits.add((destination, exit_lane))
                    route = route_geometry(self.map, self.design, list(selected), origin_lane=origin_lane)
                    route['route_id'] = 'od_{}_{}_{}_{}'.format(origin, origin_lane, destination, exit_lane)
                    routes.append(route)
            if not exits:
                raise ValueError('no reachable boundary exit for {}/{}'.format(origin,origin_lane))
        return routes

    def sample(self, entry, source, max_junctions=12, lane_change_m=35., turn_weights=None):
        road,lane,selected=entry,None,[]
        for _ in range(max_junctions):
            choices=[m for m in self.moves[road] if lane is None or self.feasible(road,lane,m['lane'],lane_change_m)]
            if not choices:
                return None, 'no_feasible_turn'
            # Sample turn types first, so extra lanes never multiply a turn's probability.
            turns=sorted({m['movement'] for m in choices})
            if turn_weights is None or turns == ['roundabout']:
                turn=source.choice(turns)
            else:
                weights=turn_weights[str(choices[0]['junction_id'])]
                largest=max(weights[t] for t in turns)
                if not largest: return None, 'zero_feasible_turn_weight'
                local=[weights[t]/largest for t in turns]
                threshold=source.random()*sum(local)
                turn=turns[-1]
                for candidate, weight in zip(turns, local):
                    threshold-=weight
                    if threshold<0:
                        turn=candidate;break
            move=source.choice([m for m in choices if m['movement']==turn])
            selected.append(dict(move))
            if move['target_road'] not in self.seams:
                return selected,None
            road,lane=self.continuation(move)
        return None,'junction_limit'

    def audit(self, route):
        check=self.graph.audit(route['route'],(route['destination'],route['destination_lane']))
        if not check['passed']:
            raise ValueError('route geometry failed: '+str(check['errors'][:3]))
        if route['origin'] not in self.entries or route['destination'] in self.seams:
            raise ValueError('route is not boundary to boundary')
        # Test the existing route monitor against the frozen path, including the exit plane.
        from traffic_demand.runtime.vehicle_registry import RouteProgress
        monitor=RouteProgress(route['route'],exit_buffer_m=20)
        crossed=False
        for p in route['route']:
            hit,bad=monitor.update(p['x'],p['y'],p['z'],(p['road_id'],p['lane_id']),yaw=p['yaw'])
            if bad: raise ValueError('route monitor rejects generated path')
            crossed |= hit
        if not crossed: raise ValueError('exit plane not reached')
        end=route['route'][-1]
        tail=self.map.get_waypoint_xodr(end['road_id'],end['lane_id'],end['s']).next(5.)
        if len(tail)!=1 or (tail[0].road_id,tail[0].lane_id)!=(route['destination'],route['destination_lane']):
            raise ValueError('terminal guard leaves exit lane')


def coverage(routes, demand, design):
    by_id={r['route_id']:r for r in routes}
    counts={str(j['id']):Counter(dict(left=0,straight=0,right=0)) for j in design['junctions']}
    lanes=Counter();entries=Counter();exits=Counter();movements=Counter()
    for row in demand:
        r=by_id[row['route_id']]; entries[r['entry_id']]+=1;exits[r['exit_id']]+=1
        for m in r['movements']:
            counts[str(m['junction_id'])][m['movement']]+=1
            lanes['{}:{}'.format(m['road'],m['lane'])]+=1
            movements['{}:{}:{}'.format(m['junction_id'],m['road'],m['movement'])]+=1
    missing={j:[t for t,n in v.items() if not n] for j,v in counts.items() if any(not n for n in v.values())}
    absent=[m for m in design['movements'] if not movements['{}:{}:{}'.format(m['junction_id'],m['road'],m['movement'])]]
    return dict(junction_turn_counts=counts,missing_turns=missing,approach_lane_counts=lanes,
                movement_counts=movements,missing_approach_movements=absent,
                entry_counts=entries,exit_counts=exits,coverage_passed=not missing)


def generate(road_map,design,seed=42,trips_per_entry=10,max_junctions=12):
    if trips_per_entry<1 or max_junctions<1: raise ValueError('positive trip and junction limits required')
    planner=RandomTurnPlanner(road_map,design);source=random.Random(seed)
    routes={};demand=[];rejected=Counter()
    for entry in planner.entries:
        for _ in range(trips_per_entry):
            for attempt in range(1000):
                selected,reason=planner.sample(entry,source,max_junctions)
                if reason:
                    rejected[reason]+=1;continue
                rid='random_'+digest(selected)[:20]
                if rid not in routes:
                    route=route_geometry(road_map,design,selected);planner.audit(route);routes[rid]=route
                r=routes[rid]
                demand.append(dict(vehicle_id='veh_{:012d}'.format(len(demand)+1),route_id=rid,
                    entry_id=r['entry_id'],exit_id=r['exit_id']))
                break
            else: raise ValueError('sampling failed to find a bounded exit path')
    return dict(route_catalog=list(routes.values()),demand=demand,
        generation=dict(seed=seed,trips_per_entry=trips_per_entry,max_junctions=max_junctions,
            rejected_attempts=dict(rejected),turn_policy='uniform feasible turn types, then uniform lane',
            limitation='Whole-trip rejection at junction limit conditions the final turn distribution; no exact one-third guarantee.'),
        preflight=coverage(list(routes.values()),demand,design))
