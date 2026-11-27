"""Keep forward control through signalised paths that TM cannot follow reliably."""
import math
from types import SimpleNamespace

from .frame_state import bounds, observed
from .ring_conflict_guard import RingConflictGuard
from .ring_signal_preview import RingSignalPreview


class ProtectedPaths:
    def __init__(self, runtime, design):
        self.runtime = runtime
        cells = design['junctions']
        self.tees = {j['id'] for j in cells if j.get('type') == 't' or j.get('missing_arm') is not None}
        self.ring_junctions = {value for item in design.get('roundabouts', [])
                               for value in item['junction_ids']}
        self.ring_roads = {value for item in design.get('roundabouts', [])
                           for value in item['ring_roads']}
        self.controllers = {}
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
                if distance < 25. and (distance < 5. or not aligned):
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
        distance = -stop.get('front_to_stop_m', -1.)
        if stop.get('state') != 'Yellow' or distance < 0:
            record.pop('yellow_decision', None)
            return stop.get('state') == 'Red' and distance >= -.2
        decision = record.get('yellow_decision')
        if decision is None or decision[0] != stop['signal_id']:
            speed = record['last_speed_mps']
            safe_to_stop = distance >= speed**2 / 8.4 + speed * .1 + .8
            decision = record['yellow_decision'] = (stop['signal_id'], safe_to_stop)
        return decision[1]

    def speed(self, record, frame, points, kind, should_stop, now):
        runtime = self.runtime
        actor = record['actor']
        policy = record.get('final_speed_command') or {}
        limit = policy.get('target_kmh')
        if limit is None:
            limit = actor.get_speed_limit()
        limit *= 1 - policy.get('reduction_pct', 0)/100
        cap = limit / 3.6
        stop = record.get('signal_wait') or {}
        if kind == 'ring':
            speed = record['last_speed_mps']
            cap = min(cap, self.signal_preview.speed_cap(points, now, speed,
                                                        bounds(record).extent.x, stop))
        if should_stop:
            distance = -stop['front_to_stop_m']
            cap = min(cap, math.sqrt(max(0., 4 * (distance - 1.1))))
        location = observed(record, 'location')
        forward = observed(record, 'transform').get_forward_vector()
        for other in frame.neighbors(record, 25):
            if other is record or 'crossed_tick' in other:
                continue
            at = observed(other, 'location')
            dx, dy = at.x - location.x, at.y - location.y
            longitudinal = dx*forward.x + dy*forward.y
            other_velocity = observed(other, 'velocity')
            if longitudinal < -.3 or abs(at.z-location.z) > 2:
                continue
            nearest = min(range(len(points)), key=lambda k: (points[k]['x']-at.x)**2 + (points[k]['y']-at.y)**2)
            distance_to_path = math.hypot(points[nearest]['x']-at.x, points[nearest]['y']-at.y)
            aligned = other['last_lane'] == record['last_lane']
            if distance_to_path > (1.6 if aligned else 2.1):
                continue
            # Coordinates on the target path separate adjacent circulating
            # lanes. Use measured relative heading for crossing movements.
            extent = bounds(other).extent
            other_forward = observed(other, 'transform').get_forward_vector()
            heading = other_forward.x*forward.x + other_forward.y*forward.y
            envelope = extent.x*abs(heading) + extent.y*math.sqrt(max(0., 1-heading**2))
            gap = max(longitudinal, nearest*.85) - bounds(record).extent.x - envelope - (2.0 if aligned else 1.1)
            lead = max(0., other_velocity.x*forward.x + other_velocity.y*forward.y) if aligned else 0.
            cap = min(cap, lead + max(0., gap)/1.15, math.sqrt(max(0., lead**2+4*gap)))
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
            should_stop = self.must_stop_for_signal(record) or ring_hold
            stop_id = stop.get('signal_id')
            has_brake = stop_id is not None and record.get('latched_brake_signal') == stop_id
            brake_now = should_stop and (ring_hold or distance >= -.2) and (has_brake or distance <= brake_at)
            if brake_now:
                record['latched_brake_signal'] = stop_id
            else:
                record.pop('latched_brake_signal', None)
            if kind is None and brake_now:
                kind = 'red'
            if kind is None:
                if actor_id in self.controllers:
                    self.remove(actor_id)
                    record.pop('protected_path', None)
                    runtime.restore_tm(record, now)
                    transform = observed(record, 'transform')
                    runtime.log.event(now, 'protected_path_released', vehicle_id=record['row']['vehicle_id'],
                                      lane=record['last_lane'], yaw_deg=transform.rotation.yaw,
                                      location=[transform.location.x, transform.location.y])
                continue
            if actor_id not in self.controllers:
                if record.get('sweep_occupancy') or (record.get('lane_change_request') or {}).get('started'):
                    continue
                actor.set_autopilot(False, runtime.tm_port)
                self.controllers[actor_id] = self.new_controller(actor)
                record['protected_path'] = kind
                runtime.log.event(now, 'protected_path_acquired', vehicle_id=record['row']['vehicle_id'],
                                  area=kind, lane=record['last_lane'])
            if kind == 'red' or brake_now:
                actor.apply_control(runtime.api.VehicleControl(brake=1.0))
                continue
            points = self.path_ahead(record)
            speed = self.speed(record, frame, points, kind, should_stop, now)
            if speed < .15:
                actor.apply_control(runtime.api.VehicleControl(brake=1.0))
                continue
            point = points[min(len(points)-1, 3)]
            goal = SimpleNamespace(transform=runtime.api.Transform(
                runtime.api.Location(x=point['x'], y=point['y'], z=point['z'])))
            actor.apply_control(self.controllers[actor_id].run_step(speed, goal))
