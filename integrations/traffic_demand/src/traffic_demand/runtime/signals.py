"""Validate and observe native traffic lights without replacing their controller."""
from .frame_state import observed, bounds, box_center_world


def must_stop_for_signal(decisions, signal_id, color, distance_m, speed_mps):
    """Hold one yellow decision per stop plane until the phase changes."""
    if color != 'Yellow' or distance_m < 0:
        decisions.pop(signal_id, None)
        return color == 'Red' and distance_m >= -.2
    if signal_id not in decisions:
        stopping_distance = speed_mps**2 / 7.0 + speed_mps * .2 + .9
        decisions[signal_id] = distance_m >= stopping_distance
    return decisions[signal_id]


class NativeSignals:
    def __init__(self, world, design, stop_lines=None):
        self.world = world
        self.lights = {a.get_opendrive_id(): a for a in world.get_actors().filter('traffic.traffic_light')}
        if set(self.lights) != set(design['signals']):
            raise RuntimeError('native signal IDs differ from manifest')
        self.rows, self.stops = {}, {}
        self.seen, self.previous = {}, {}
        self.transitions = 0
        designed = {(r['road_id'], r['lane_id']): r for r in (stop_lines or [])}
        road_map = world.get_map()
        for sid, light in sorted(self.lights.items()):
            spec = design['signals'][sid]
            affected = {(p.road_id, p.lane_id) for p in light.get_affected_lane_waypoints()}
            expected = {(spec['road_id'], lane) for lane in spec['incoming_lanes']}
            if affected != expected:
                raise RuntimeError('native signal lane mismatch: ' + sid)
            times = (light.get_green_time(), light.get_yellow_time(), light.get_red_time())
            if light.is_frozen() or any(not 0 < t <= 300 for t in times):
                raise RuntimeError('frozen/invalid/long-cycle native signal: ' + sid)
            self.rows[sid] = dict(signal_id=sid, actor_id=light.id,
                group=sorted(a.get_opendrive_id() for a in light.get_group_traffic_lights()),
                green_s=times[0], yellow_s=times[1], red_s=times[2], frozen=False,
                initial_state=str(light.get_state()), affected_lanes=sorted(affected))
            self.seen[sid] = set()
            stops = light.get_stop_waypoints()
            if not stops:
                raise RuntimeError('native signal has no stop waypoint: ' + sid)
            for waypoint in stops:
                rule = designed.get((waypoint.road_id, waypoint.lane_id))
                if rule is not None:
                    waypoint = road_map.get_waypoint_xodr(rule['road_id'], rule['lane_id'], rule['s_m'])
                    if waypoint is None:
                        raise RuntimeError('designed stop line is not on a valid lane')
                transform = waypoint.transform
                location, forward = transform.location, transform.get_forward_vector()
                self.stops[(waypoint.road_id, waypoint.lane_id)] = dict(
                    signal_id=sid, x=location.x, y=location.y, dx=forward.x, dy=forward.y, s=waypoint.s,
                    source='map safety_rules designed stop line' if rule else 'native stop waypoint')

    def observe(self, now, log=None, check_parameters=False):
        for sid, light in self.lights.items():
            state = str(light.get_state())
            if state not in ('Red', 'Yellow', 'Green'):
                raise RuntimeError('native signal is off/unknown: ' + sid)
            if check_parameters:
                row = self.rows[sid]
                if light.is_frozen() or (light.get_green_time(), light.get_yellow_time(), light.get_red_time()) != (
                        row['green_s'], row['yellow_s'], row['red_s']):
                    raise RuntimeError('native signal parameters changed during run: ' + sid)
            self.seen[sid].add(state)
            if self.previous.get(sid) != state:
                self.transitions += 1
                if log is not None:
                    log.event(now, 'signal_state', signal_id=sid, state=state)
            self.previous[sid] = state

    def preflight_seconds(self):
        return max(sum(self.rows[s]['green_s']+self.rows[s]['yellow_s']+self.rows[s]['red_s']
                       for s in row['group']) for row in self.rows.values()) + 1.0

    def assert_cycled(self):
        missing = [sid for sid, states in self.seen.items() if not {'Red', 'Green', 'Yellow'} <= states]
        if missing:
            raise RuntimeError('native signal cycle not observed: ' + ','.join(missing))

    def vehicle_evidence(self, record, waypoint, location, speed, now, log):
        record.pop('signal_wait', None)
        if waypoint is None:
            record.pop('previous_stop_signal', None)
            return
        key = (waypoint.road_id, waypoint.lane_id)
        stop = self.stops.get(key)
        if stop is None:
            record.pop('previous_stop_signal', None)
            return
        sid = stop['signal_id']
        state = str(self.lights[sid].get_state())
        actor = record['actor']
        # Vehicle front plane in CARLA world coordinates (bbox centre included).
        vertices = bounds(record).get_world_vertices(observed(record, 'transform'))
        signed = max((v.x-stop['x'])*stop['dx']+(v.y-stop['y'])*stop['dy'] for v in vertices)
        record['signal_wait'] = dict(signal_id=sid, state=state, front_to_stop_m=signed,
                                     waiting=state == 'Red' and -25 <= signed <= .5 and speed < .5)
        history = record.setdefault('signals', {})
        previous = history.get(sid) if record.get('previous_stop_signal') == sid else None
        record['previous_stop_signal'] = sid
        if -18 <= signed <= 0.5 and state == 'Red' and speed < 0.2:
            if sid not in record.setdefault('red_stops', set()):
                record['red_stops'].add(sid)
                log.event(now, 'red_light_stop', vehicle_id=record['row']['vehicle_id'],
                          route_id=record['row']['route_id'], signal_id=sid, front_to_stop_m=signed)
        if previous and previous[0] < 0 <= signed:
            allowed = state in ('Green', 'Yellow') or previous[1] in ('Green', 'Yellow')
            kind = 'signal_crossing' if allowed else 'red_light_crossing'
            record.setdefault('crossings', []).append(dict(signal_id=sid, state=state, sim_s=now,
                                                           previous_state=previous[1], allowed=allowed))
            log.event(now, kind, vehicle_id=record['row']['vehicle_id'], route_id=record['row']['route_id'],
                      signal_id=sid, state=state, previous_state=previous[1], speed_mps=speed,
                      front_to_stop_m=signed, stop_line_source=stop['source'])
            if not allowed:
                record['red_violation'] = True
        history[sid] = (signed, state)
