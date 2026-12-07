"""Keep forward control through signalised paths that TM cannot follow reliably."""
import math
from types import SimpleNamespace

from .frame_state import bounds, observed
from .forward_safety import longitudinal_speed, safely_aligned
from .ring_conflict_guard import RingConflictGuard
from .ring_signal_preview import RingSignalPreview
from .signals import must_stop_for_signal


def same_direction_adjacent_ring_lane(current, other, ring_roads):
    """Return whether two actors occupy adjacent lanes on one ring road."""
    if current is None or other is None or current[0] != other[0]:
        return False
    if current[0] not in ring_roads or current[1] * other[1] <= 0:
        return False
    return abs(current[1] - other[1]) == 1


def tee_curve_speed_cap(points):
    """Brake ahead of a turn to limit lateral acceleration on the protected path."""
    max_lateral_acceleration = 2.5
    comfortable_deceleration = 2.0
    cap = math.inf
    distance = 0.
    step = 3
    for index in range(0, len(points) - 2 * step, step):
        start, middle, end = points[index], points[index + step], points[index + 2 * step]
        ax, ay = middle['x'] - start['x'], middle['y'] - start['y']
        bx, by = end['x'] - middle['x'], end['y'] - middle['y']
        first_segment = math.hypot(ax, ay)
        denominator = first_segment * math.hypot(bx, by) * math.hypot(ax + bx, ay + by)
        cross = abs(ax * by - ay * bx)
        if cross > 1e-6 and denominator > 1e-6:
            curvature = 2 * cross / denominator
            turn_speed_sq = max_lateral_acceleration / curvature
            cap = min(cap, math.sqrt(turn_speed_sq + 2 * comfortable_deceleration * distance))
        distance += first_segment
    return cap


class ProtectedPaths:
    def __init__(self, runtime, design):
        self.runtime = runtime
        cells = design['junctions']
        # The junction-wide curvature controller was calibrated for heterogeneous
        # junctions. Pure networks use the same event-triggered safety guard.
        self.tees = {j['id'] for j in cells
                     if design.get('config', {}).get('type') == 'heterogeneous'
                     and (j.get('type') == 't' or j.get('missing_arm') is not None)}
        self.ring_junctions = {value for item in design.get('roundabouts', [])
                               for value in item['junction_ids']}
        self.ring_roads = {value for item in design.get('roundabouts', [])
                           for value in item['ring_roads']}
        self.controllers = {}
        self.junction_admission = None
        self.ready = {}
        self.signal_preview = RingSignalPreview(runtime.signals)
        rings = design.get('roundabouts', [])
        self.ring_right_of_way = RingConflictGuard(rings, runtime.world.get_map() if rings else None)

    def new_controller(self, actor):
        return self.runtime.controller_class(
            actor, args_lateral=dict(K_P=1.4, K_D=.08, K_I=0, dt=.05),
            args_longitudinal=dict(K_P=1, K_D=0, K_I=.04, dt=.05),
            max_throttle=.65, max_brake=1.)

    def remove(self, actor_id):
        self.controllers.pop(actor_id, None)
        self.ready.pop(actor_id, None)

    def area(self, record):
        waypoint = record.get('frame_waypoint')
        progress = record['progress']
        if waypoint is None or progress.stage_index < 0:
            return None
        if waypoint.is_junction:
            if waypoint.junction_id in self.ring_junctions:
                return 'ring'
            if waypoint.junction_id in self.tees:
                return 'tee'
        if waypoint.road_id in self.ring_roads:
            return 'ring'
        stages = progress.stages
        index = progress.stage_index
        stage = stages[index]
        if stage['key'] != ('road', waypoint.road_id):
            return None
        if index and record.get('protected_path') == 'ring':
            previous = stages[index - 1]['key']
            if previous[0] == 'junction' and previous[1] in self.ring_junctions:
                entrance = progress.points[stage['first']]
                distance = abs(waypoint.s - entrance['s'])
                transform = observed(record, 'transform')
                reference = waypoint.transform
                yaw_error = abs((transform.rotation.yaw - reference.rotation.yaw + 180) % 360 - 180)
                tangent = reference.get_forward_vector()
                dx = transform.location.x - reference.location.x
                dy = transform.location.y - reference.location.y
                lateral_error = abs(dx * tangent.y - dy * tangent.x)
                aligned = (waypoint.lane_id == entrance['lane_id'] and yaw_error < 4
                           and lateral_error < .45)
                if distance < max(5., bounds(record).extent.x + .8) or not aligned:
                    return 'ring'
        if index + 1 == len(stages):
            return None
        following = stages[index + 1]['key']
        if following[0] != 'junction' or waypoint.lane_id != stage['lanes'][-1]:
            return None
        remaining = abs(progress.points[stage['last']]['s'] - waypoint.s)
        if following[1] in self.ring_junctions and remaining <= 29:
            return 'ring'
        if remaining <= 21 and following[1] in self.tees:
            return 'tee'
        return None

    def path_ahead(self, record):
        progress = record['progress']
        points = progress.points
        actor_id = record['actor'].id
        saved_progress, saved_index = self.ready.get(actor_id, (progress, progress.index))
        index = saved_index if saved_progress is progress else progress.index
        location = observed(record, 'location')
        lower = max(0, min(progress.index, index) - 2)
        upper = min(len(points), max(index + 8, progress.index + 3))
        index = min(range(lower, upper), key=lambda k: (points[k]['x'] - location.x)**2
                    + (points[k]['y'] - location.y)**2)
        if saved_progress is progress:
            index = max(saved_index, index)
        self.ready[actor_id] = (progress, index)
        return points[index:index + 24]

    def must_stop_for_signal(self, record):
        stop = record.get('signal_wait') or {}
        decisions = record.setdefault('protected_yellow_decisions', {})
        if not stop:
            decisions.clear()
            return False
        signal_id = stop['signal_id']
        for previous in tuple(decisions):
            if previous != signal_id:
                decisions.pop(previous)
        distance = -stop.get('front_to_stop_m', -1.)
        return must_stop_for_signal(decisions, signal_id, stop['state'], distance, record['last_speed_mps'])

    def speed(self, record, frame, points, kind, should_stop, now):
        runtime = self.runtime
        actor = record['actor']
        policy = record.get('final_speed_command') or {}
        limit = policy.get('target_kmh')
        if limit is None:
            limit = actor.get_speed_limit()
        limit *= 1 - policy.get('reduction_pct', 0)/100
        cap = limit / 3.6
        constraint = None
        stop = record.get('signal_wait') or {}
        if kind == 'ring':
            speed = record['last_speed_mps']
            cap = min(cap, self.signal_preview.speed_cap(points, now, speed,
                                                        bounds(record).extent.x, stop))
        elif kind == 'tee':
            cap = min(cap, tee_curve_speed_cap(points))
        if should_stop:
            distance = -stop['front_to_stop_m']
            cap = min(cap, math.sqrt(max(0., 4 * (distance - 1.1))))
        location = observed(record, 'location')
        forward = observed(record, 'transform').get_forward_vector()
        for other in frame.neighbors(record, 25):
            if other is record or 'crossed_tick' in other:
                continue
            if self.junction_admission is not None and self.junction_admission.independent_paths(record, other):
                continue
            at = observed(other, 'location')
            dx, dy = at.x - location.x, at.y - location.y
            longitudinal = dx*forward.x + dy*forward.y
            other_velocity = observed(other, 'velocity')
            if longitudinal < -.3 or abs(at.z-location.z) > 2:
                continue
            adjacent_ring_lane = same_direction_adjacent_ring_lane(
                record.get('last_lane'), other.get('last_lane'), self.ring_roads)
            nearest = min(range(len(points)), key=lambda k: (points[k]['x']-at.x)**2 + (points[k]['y']-at.y)**2)
            distance_to_path = math.hypot(points[nearest]['x']-at.x, points[nearest]['y']-at.y)
            aligned = other['last_lane'] == record['last_lane']
            if adjacent_ring_lane:
                lateral = abs(dx*forward.y-dy*forward.x)
                lane_width = getattr(record.get('frame_waypoint'), 'lane_width', 3.5)
                if lateral > lane_width + 1.0:
                    continue
                aligned = True
                distance_to_path = 0.
            # Coordinates on the target path separate adjacent circulating
            # lanes. Use measured relative heading for crossing movements.
            extent = bounds(other).extent
            other_forward = observed(other, 'transform').get_forward_vector()
            heading = other_forward.x*forward.x + other_forward.y*forward.y
            envelope = extent.x*abs(heading) + extent.y*math.sqrt(max(0., 1-heading**2))
            swept_width = extent.y*abs(heading) + extent.x*math.sqrt(max(0., 1-heading**2))
            if distance_to_path > bounds(record).extent.y + swept_width + .25:
                continue
            gap = longitudinal - bounds(record).extent.x - envelope - (2.0 if aligned else 1.1)
            lead = max(0., other_velocity.x*forward.x + other_velocity.y*forward.y) if aligned else 0.
            candidate = min(lead + max(0., gap)/1.15, math.sqrt(max(0., lead**2+4*gap)))
            if candidate < cap:
                cap = candidate
                constraint = dict(vehicle_id=other['row']['vehicle_id'], gap_m=gap)
        record['protected_control'] = dict(reason='path_gap' if constraint else 'path_speed',
                                           cap_kmh=cap*3.6, constraint=constraint)
        return cap*3.6

    def advance(self, now, frame, active):
        runtime = self.runtime
        if self.ring_junctions:
            self.ring_right_of_way.update(active, now, runtime.log)
        for actor_id in set(self.controllers)-active.keys():
            self.remove(actor_id)
        for actor_id, record in active.items():
            if actor_id in runtime.drivers or record.get('external_control') or 'crossed_tick' in record:
                self.remove(actor_id)
                continue
            actor = record['actor']
            kind = self.area(record)
            stop = record.get('signal_wait') or {}
            distance = -stop.get('front_to_stop_m', 1.)
            speed = record['last_speed_mps']
            brake_at = max(3., speed**2 / 4. + speed * .1 + 1.3)
            ring_hold = actor_id in self.ring_right_of_way.held
            safety = record.get('forward_safety')
            hard_gap = safety is not None and safety[3]
            boundary_hold = record.get('boundary_speed_cap', 1.) < .1
            backing = longitudinal_speed(record) < -.25
            watching_handoff = now <= record.get('tm_handoff_until', -1.)
            if actor_id not in self.controllers and watching_handoff:
                backing = backing or actor.get_control().reverse
            if backing:
                record.setdefault('reverse_recovery_s', now)
                record.pop('stable_forward_since', None)
            elif 'reverse_recovery_s' in record:
                if longitudinal_speed(record) >= .35:
                    record.setdefault('stable_forward_since', now)
                else:
                    record.pop('stable_forward_since', None)
                if now - record.get('stable_forward_since', now) >= .5:
                    record.pop('reverse_recovery_s', None)
                    record.pop('stable_forward_since', None)
            reverse_recovery = 'reverse_recovery_s' in record
            if backing or hard_gap or boundary_hold:
                record['forward_handoff'] = True
            recovering = record.get('forward_handoff', False)
            if recovering and kind is None and not (reverse_recovery or hard_gap or boundary_hold) and safely_aligned(record):
                record.pop('forward_handoff')
            if kind is None and record.get('forward_handoff'):
                kind = 'forward'
            should_stop = self.must_stop_for_signal(record) or ring_hold
            stop_id = stop.get('signal_id')
            has_brake = stop_id is not None and record.get('latched_brake_signal') == stop_id
            brake_now = should_stop and (ring_hold or distance >= -.2) and (has_brake or distance <= brake_at)
            admission = record.get('junction_admission_hold')
            admission_brake = admission is not None and admission['distance_m'] <= brake_at
            if brake_now:
                record['latched_brake_signal'] = stop_id
            else:
                record.pop('latched_brake_signal', None)
            if kind is None and (brake_now or admission_brake):
                kind = 'red'
            if kind is None:
                if actor_id in self.controllers:
                    if not safely_aligned(record):
                        record['forward_handoff'] = True
                        kind = 'forward'
                    else:
                        self.remove(actor_id)
                        record.pop('protected_path', None)
                        record.pop('protected_control', None)
                        record.pop('protected_yellow_decisions', None)
                        runtime.restore_tm(record, now)
                        transform = observed(record, 'transform')
                        runtime.log.event(now, 'protected_path_released', vehicle_id=record['row']['vehicle_id'],
                                          lane=record['last_lane'], yaw_deg=transform.rotation.yaw,
                                          location=[transform.location.x, transform.location.y])
                elif recovering:
                    runtime.restore_tm(record, now)
                if kind is None:
                    continue
            if actor_id not in self.controllers:
                if (not record.get('forward_handoff') and
                        (record.get('sweep_occupancy') or (record.get('lane_change_request') or {}).get('started'))):
                    continue
                actor.set_autopilot(False, runtime.tm_port)
                self.controllers[actor_id] = self.new_controller(actor)
                record['protected_path'] = kind
                runtime.log.event(now, 'protected_path_acquired', vehicle_id=record['row']['vehicle_id'],
                                  area=kind, lane=record['last_lane'])
            guard_reason = 'reverse' if backing else 'front_gap' if hard_gap else 'boundary' if boundary_hold else None
            if guard_reason and guard_reason != record.get('forward_guard_reason'):
                runtime.log.event(now, 'forward_safety_brake', vehicle_id=record['row']['vehicle_id'],
                                  lane=record.get('last_lane'), reason=guard_reason, front=safety)
            record['forward_guard_reason'] = guard_reason
            if kind == 'red' or brake_now or admission_brake or backing or hard_gap or boundary_hold:
                stop_reason = 'junction_admission' if admission_brake else 'ring_hold' if ring_hold else 'signal'
                record['protected_control'] = dict(reason=guard_reason or stop_reason,
                                                   signal_id=stop_id, cap_kmh=0.)
                actor.apply_control(runtime.api.VehicleControl(brake=1.0))
                continue
            points = self.path_ahead(record)
            speed = self.speed(record, frame, points, kind, should_stop, now)
            if kind == 'forward':
                speed = min(speed, 12.)
                record['protected_control']['cap_kmh'] = speed
            if speed < .15:
                actor.apply_control(runtime.api.VehicleControl(brake=1.0))
                continue
            location = observed(record, 'location')
            forward = observed(record, 'transform').get_forward_vector()
            point = points[min(len(points)-1, 3)]
            ahead = (point['x']-location.x)*forward.x + (point['y']-location.y)*forward.y
            if ahead <= 0:
                record['protected_control'].update(reason='reference_behind', reference_ahead_m=ahead, cap_kmh=0.)
                actor.apply_control(runtime.api.VehicleControl(brake=1.0))
                continue
            goal = SimpleNamespace(transform=runtime.api.Transform(
                runtime.api.Location(x=point['x'], y=point['y'], z=point['z'])))
            actor.apply_control(self.controllers[actor_id].run_step(speed, goal))
