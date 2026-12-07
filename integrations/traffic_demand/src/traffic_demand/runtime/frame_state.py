"""One observation per actor, local spatial queries and one final speed command."""
import math
from collections import defaultdict, deque, Counter


def observed(record, field):
    sample = record.get('frame_sample')
    if sample is not None:
        return sample[field]
    actor = record['actor']
    return {'location': actor.get_location, 'velocity': actor.get_velocity,
            'transform': actor.get_transform}[field]()


def bounds(record):
    if 'bounding_box' not in record:
        record['bounding_box'] = record['actor'].bounding_box
    return record['bounding_box']


def box_center_world(record):
    """CARLA Transform.transform mutates its argument; never pass cached geometry."""
    offset = bounds(record).location
    fresh = type(offset)(x=offset.x, y=offset.y, z=offset.z)
    return observed(record, 'transform').transform(fresh)


def speed_limit(record):
    sample = record.get('frame_sample')
    if sample is None:
        return record['actor'].get_speed_limit()
    if 'speed_limit' not in sample:
        sample['speed_limit'] = record['actor'].get_speed_limit()
    return sample['speed_limit']


class FrameState:
    cell_m = 40.0

    def __init__(self, active, snapshot=None):
        self.active = active
        self.cells = defaultdict(list)
        self.max_speed = 0.0
        self.max_length = 0.0
        for aid, record in active.items():
            actor = record['actor']
            sample = snapshot.find(aid) if snapshot is not None else None
            source = sample if sample is not None else actor
            transform, velocity = source.get_transform(), source.get_velocity()
            location = transform.location
            record['frame_sample'] = dict(location=location, velocity=velocity, transform=transform)
            self.max_speed = max(self.max_speed, math.hypot(velocity.x, velocity.y))
            self.max_length = max(self.max_length, bounds(record).extent.x)
            self.cells[self.cell(location)].append(record)

    def cell(self, location):
        return (math.floor(location.x/self.cell_m), math.floor(location.y/self.cell_m))

    def neighbors(self, record, radius=40):
        location = observed(record, 'location')
        x, y = self.cell(location)
        n = int(math.ceil(radius/self.cell_m))
        for ix in range(x-n, x+n+1):
            for iy in range(y-n, y+n+1):
                for other in self.cells.get((ix, iy), ()):
                    # Terminated records may remain in this frame's index.
                    if other['actor'].id not in self.active:
                        continue
                    pos = observed(other, 'location')
                    if abs(pos.x-location.x) <= radius and abs(pos.y-location.y) <= radius:
                        yield other

    def values(self):
        return self.active.values()


class SpeedCommands:
    """Keep persistent policy separate from this tick's temporary safety caps."""
    def __init__(self, tm, active, target_speed, protect_waiting_at_red=False):
        self.tm, self.active, self.target_speed = tm, active, target_speed
        self.protect_waiting_at_red = protect_waiting_at_red
        self.caps = {}
        self.by_actor = {id(r['actor']): r for r in active.values()}
        self.stats = Counter()
        self.temporary = False

    def __getattr__(self, name):
        return getattr(self.tm, name)

    def _put(self, actor, target, reduction):
        record = self.by_actor[id(actor)]
        value = (target, reduction)
        if self.temporary:
            self.caps[id(actor)] = value
        else:
            record['speed_policy_command'] = value

    def vehicle_percentage_speed_difference(self, actor, reduction):
        self._put(actor, None, reduction)

    def set_desired_speed(self, actor, speed):
        self._put(actor, speed, 0)

    def commit(self, now=None):
        for record in self.active.values():
            if 'crossed_tick' in record or record.get('external_control'):
                continue
            actor = record['actor']
            key = id(actor)
            base = record.get('speed_policy_command', (self.target_speed, 0))
            cap = self.caps.get(key)
            command = base
            reason = record.get('speed_reason', 'cruise')
            if self.protect_waiting_at_red:
                signal = record.get('signal_wait')
                if (signal and signal['state'] == 'Red'
                        and -30 <= signal['front_to_stop_m'] <= 0):
                    # Reuse the observed front-to-plane distance. Allow for
                    # response time and stop before the monitored plane.
                    remaining = max(0.0, -signal['front_to_stop_m'] - 1.5)
                    deceleration = 2.0
                    response_s = 0.5
                    response = deceleration * response_s
                    allowed_kmh = (math.sqrt(response**2 + 2 * deceleration * remaining)
                                   - response) * 3.6
                    nominal = speed_limit(record) if command[0] is None else command[0]
                    if allowed_kmh < nominal * (1 - command[1] / 100):
                        command = (allowed_kmh, 0)
                        reason = 'red_stop_line_guard'
            safety = record.get('forward_safety')
            boundary = record.get('boundary_speed_cap')
            admission = record.get('junction_admission_hold')
            if safety is not None or boundary is not None or admission is not None:
                nominal = speed_limit(record) if command[0] is None else command[0]
                effective = nominal * (1 - command[1] / 100)
                if safety is not None and safety[0] < effective:
                    command, reason = (safety[0], 0), 'forward_gap'
                    effective = safety[0]
                if boundary is not None and boundary < effective:
                    command, reason = (boundary, 0), 'boundary_approach'
                    effective = boundary
                if admission is not None:
                    remaining = max(0., admission['distance_m'] - 1.5)
                    allowed = (math.sqrt(1. + 4.*remaining) - 1.) * 3.6
                    if allowed < effective:
                        command, reason = (allowed, 0), 'junction_admission'
            if cap is not None:
                limit = speed_limit(record) if command[0] is None or cap[0] is None else 1
                effective = (limit if command[0] is None else command[0])*(1-command[1]/100)
                sweep = (limit if cap[0] is None else cap[0])*(1-cap[1]/100)
                if sweep < effective:
                    if record.get('lane_task_control_active'):
                        record['lane_task_recovery_cap_kmh'] = effective
                    command, reason = cap, 'sweep_guard'
            record['final_speed_command'] = dict(target_kmh=command[0], reduction_pct=command[1], reason=reason)
            previous = record.get('last_submitted_speed')
            if previous is not None and previous[0] == command[0] and abs(previous[1]-command[1]) < .01:
                self.stats['speed_commands_skipped'] += 1
                continue
            if command[0] is None:
                self.tm.vehicle_percentage_speed_difference(actor, command[1])
            else:
                self.tm.set_desired_speed(actor, command[0]*(1-command[1]/100))
            record['last_submitted_speed'] = command
            record['last_speed_command_s'] = now
            self.stats['speed_commands_sent'] += 1


def trace_sample(record, now, log):
    """At most 100 compact samples per vehicle; disk windows only on anomalies."""
    location, velocity = observed(record, 'location'), observed(record, 'velocity')
    speed = math.hypot(velocity.x, velocity.y)
    previous = record.get('progress_anchor')
    if previous is None or math.hypot(location.x-previous[0], location.y-previous[1]) >= 1:
        record['progress_anchor'] = (location.x, location.y, now)
        record['no_progress_s'] = 0.0
    else:
        record['no_progress_s'] = now-previous[2]
    if speed < .5:
        record.setdefault('stopped_since', now)
    else:
        record.pop('stopped_since', None)
    record['continuous_stopped_s'] = now-record.get('stopped_since', now)
    request_state = record.get('lane_change_request') or {}
    if record.get('signal_wait', {}).get('waiting'):
        cause = 'red_wait'
    elif record.get('gap_negotiation'):
        cause = 'gap_handoff'
    elif request_state.get('started'):
        cause = 'lateral_settling' if request_state.get('phase') == 'settling' else 'lateral_execution'
    elif record.get('lane_change_blocker'):
        cause = 'gap_resource_wait'
    else:
        cause = 'queue_or_native_control'
    record['stagnation_reason'] = cause
    if now < record.get('trace_next_s', -1):
        return
    request = record.get('lane_change_request') or {}
    interval = .1 if request.get('started') or record.get('sweep_occupancy') else .5
    record['trace_next_s'] = now+interval
    waypoint = record.get('frame_waypoint')
    if waypoint is not None and waypoint.is_junction and .35 <= speed <= 4:
        forward = observed(record, 'transform').get_forward_vector()
        reversing = velocity.x*forward.x + velocity.y*forward.y < -.35
        if reversing and not record.get('reverse_reported'):
            actor = record['actor']
            control = actor.get_control()
            record['reverse_reported'] = True
            log.event(now, 'junction_reverse_motion', vehicle_id=record['row']['vehicle_id'],
                      road_id=waypoint.road_id, lane_id=waypoint.lane_id, speed_mps=speed,
                      reverse=control.reverse, throttle=control.throttle, brake=control.brake,
                      x=location.x, y=location.y,
                      command=record.get('final_speed_command'))
        elif not reversing:
            record.pop('reverse_reported', None)
    else:
        record.pop('reverse_reported', None)
    trace = record.setdefault('control_trace', deque(maxlen=100))
    command = record.get('final_speed_command') or {}
    safety = record.get('forward_safety')
    effective_forward_gap = (dict(vehicle_id=safety[1], gap_m=safety[2], cap_kmh=safety[0], emergency=safety[3])
                             if safety is not None and (safety[3] or command.get('reason') == 'forward_gap') else None)
    trace.append(dict(sim_s=now, x=location.x, y=location.y, speed_mps=speed,
                      yaw=observed(record, 'transform').rotation.yaw,
                      lane=record.get('last_lane'), phase=request.get('phase', 'idle'),
                      command=command, forward_gap=effective_forward_gap,
                      manual_control=(record.get('lane_task_control') if record.get('lane_task_control_active')
                                      else record.get('protected_control') if record.get('protected_path') else None),
                      stopped_s=record['continuous_stopped_s'], no_progress_s=record['no_progress_s'],
                      blocker=record.get('sweep_guard_leader') or record.get('lane_change_blocker'),
                      stagnation_reason=cause,
                      signal=record.get('signal_wait'), gap_negotiation=record.get('gap_negotiation'),
                      lane_window=record.get('lane_window')))
    stalled = record['no_progress_s'] >= 30
    if stalled and not record.get('stall_reported'):
        record['stall_reported'] = True
        log.event(now, 'vehicle_stagnation', vehicle_id=record['row']['vehicle_id'],
                  command=record.get('final_speed_command'), control_trace=list(trace))
    elif not stalled and record.pop('stall_reported', False):
        log.event(now, 'vehicle_progress_resumed', vehicle_id=record['row']['vehicle_id'])
