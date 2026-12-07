"""Opt-in adjacent-lane execution using CARLA's bundled VehiclePIDController.

Experimental. Caller owns handing back to TM and restoring route guidance.
"""
import math
from types import SimpleNamespace
from .lane_task_path import CHANGE_LENGTH_M, adjacent_path
from .frame_state import bounds, box_center_world, observed
from .lane_change_coordinator import rear_braking_metrics
from .signals import must_stop_for_signal


class LaneTaskDriver:
    def __init__(self, actor, waypoint, target, api, controller_class):
        self.actor,self.source,self.target,self.api=actor,waypoint,target,api
        self.path=adjacent_path(waypoint,target,api)
        self.transition_length_m = CHANGE_LENGTH_M
        self.speed_limit_kmh = None
        if not self.path and actor.get_velocity().length() <= 4:
            self.path = adjacent_path(waypoint, target, api, length_m=16, tail_m=4,
                                      min_width_m=3.25)
            if self.path:
                self.speed_limit_kmh = 12
                self.transition_length_m = 16
        if not self.path:raise ValueError('no legal adjacent execution path')
        self.controller=controller_class(actor,
            args_lateral=dict(K_P=1.95,K_D=.01,K_I=1.0,dt=.05),
            args_longitudinal=dict(K_P=1.0,K_D=0,K_I=.05,dt=.05),max_brake=1.0)
        self.phase='executing';self.stable_since=None
        self.recovering = False

    def source_lane_cleared(self, record):
        waypoint = record.get('frame_waypoint')
        return bool(waypoint is not None and waypoint.road_id == self.source.road_id
                    and waypoint.lane_id == self.target and record.get('lateral_contained'))

    def reference_index(self, progress, speed):
        lookahead = max(3, min(6, speed * .5))
        return min(len(self.path) - 1, max(0, int(progress + lookahead)))

    def forward_lane_point(self, waypoint, lane, distance):
        candidates = ((waypoint,) if waypoint.lane_id == lane else
                      (waypoint.get_left_lane(), waypoint.get_right_lane()))
        target = next((w for w in candidates if w is not None and w.lane_id == lane
                       and w.road_id == self.source.road_id), None)
        if target is None:
            return None
        ahead = [w for w in target.next(distance)
                 if w.road_id == target.road_id and w.lane_id == lane and not w.is_junction]
        return ahead[0].transform.location if len(ahead) == 1 else None

    def recovery_target(self, record, waypoint, neighbors):
        """Check the swept envelope before a stopped task realigns at crawl speed."""
        if waypoint.lane_id not in (self.source.lane_id, self.target):
            return None
        origin = box_center_world(record)
        tangent = waypoint.transform.get_forward_vector()
        ego = bounds(record).extent
        alignment_yaw = abs((observed(record, 'transform').rotation.yaw -
                             waypoint.transform.rotation.yaw + 180) % 360 - 180)
        if alignment_yaw > 25.:
            return None
        length = math.hypot(ego.x, ego.y)
        for lane in (self.target, self.source.lane_id):
            if lane != waypoint.lane_id:
                edge = next((side for side, neighbor in (('Left', waypoint.get_left_lane()),
                                                         ('Right', waypoint.get_right_lane()))
                             if neighbor is not None and neighbor.road_id == waypoint.road_id
                             and neighbor.lane_id == lane), None)
                if edge is None:
                    continue
                permission = int(getattr(self.api.LaneChange, edge))
                stations = (waypoint, *waypoint.next(3.), *waypoint.next(6.))
                if len(stations) != 3 or any(w.road_id != waypoint.road_id or w.lane_id != waypoint.lane_id
                                             or not int(w.lane_change) & permission for w in stations):
                    continue
            point = self.forward_lane_point(waypoint, lane, 6.)
            if point is None:
                continue
            along_path = (point.x-origin.x)*tangent.x + (point.y-origin.y)*tangent.y
            if not 3. <= along_path <= 7.:
                continue
            lateral = (point.x-origin.x)*tangent.y - (point.y-origin.y)*tangent.x
            width = min(length, ego.y + ego.x*math.sin(math.radians(max(12., alignment_yaw))))
            blocked = False
            for other in neighbors:
                if other is record or 'crossed_tick' in other:
                    continue
                position = box_center_world(other)
                if abs(position.z-origin.z) > 2.:
                    continue
                dx, dy = position.x-origin.x, position.y-origin.y
                along = dx*tangent.x + dy*tangent.y
                side = dx*tangent.y - dy*tangent.x
                other_box = bounds(other).extent
                heading = observed(other, 'transform').get_forward_vector()
                dot = abs(heading.x*tangent.x + heading.y*tangent.y)
                cross = abs(heading.x*tangent.y - heading.y*tangent.x)
                other_width = other_box.x*cross + other_box.y*dot
                if not min(0., lateral)-width-other_width-.2 <= side <= max(0., lateral)+width+other_width+.2:
                    continue
                other_length = other_box.x*dot + other_box.y*cross
                velocity = observed(other, 'velocity')
                approach = max(0., velocity.x*tangent.x + velocity.y*tangent.y) if along < 0 else 0.
                if -length-other_length-1.5-approach*2. <= along <= 6.+length+other_length+1.5:
                    blocked = True
                    break
            if not blocked:
                return lane, point
        return None

    def step(self, now, waypoint, record, neighbors, signals, speed_cap_kmh=None):
        a=self.actor;loc=observed(record, 'location');wp=waypoint
        if wp is None or wp.road_id!=self.source.road_id:
            return self.api.VehicleControl(brake=1),False,'left_execution_road'
        forward=self.source.transform.get_forward_vector()
        relative=(loc.x-self.source.transform.location.x)*forward.x+(loc.y-self.source.transform.location.y)*forward.y
        velocity = observed(record, 'velocity')
        speed = velocity.length()
        ego_speed = max(0, velocity.x*forward.x + velocity.y*forward.y)
        target_only = bool(record.get('lane_task_source_cleared'))
        if (wp.lane_id == self.source.lane_id and record.get('lateral_contained')
                and record.get('continuous_stopped_s', 0) >= 25
                and record.get('no_progress_s', 0) >= 25):
            self.phase = 'returning_to_source'
        neighbors = tuple(neighbors)
        recovery_cap = record.pop('lane_task_recovery_cap_kmh', None)
        choice = None
        if (not record.get('lateral_contained') and
                (getattr(self, 'recovering', False) or
                 (record.get('continuous_stopped_s', 0.) >= 25. and record.get('no_progress_s', 0.) >= 25.))):
            if recovery_cap is None and speed_cap_kmh is not None and speed_cap_kmh > 0:
                recovery_cap = speed_cap_kmh
            if recovery_cap is not None:
                choice = self.recovery_target(record, wp, neighbors)
                if choice:
                    self.recovering = True
                    self.phase = 'returning_to_source' if choice[0] == self.source.lane_id else 'executing'
                    speed_cap_kmh = min(recovery_cap, 6.)
        source_only = self.phase == 'returning_to_source'
        settle_lane = self.source.lane_id if source_only else self.target
        index = self.reference_index(relative, speed)
        target_point = self.path[index]
        local_alignment = (source_only and record.get('lateral_contained')) or target_only
        if local_alignment or index == len(self.path) - 1:
            ahead = self.forward_lane_point(wp, settle_lane, max(2., min(6., speed * .5)))
            if ahead is not None:
                target_point = ahead
            elif local_alignment:
                center = wp.transform.location
                tangent = wp.transform.get_forward_vector()
                target_point = self.api.Location(x=center.x + 2*tangent.x,
                                                 y=center.y + 2*tangent.y,
                                                 z=center.z + 2*tangent.z)
        if choice:
            target_point = choice[1]
        target_wp = SimpleNamespace(transform=self.api.Transform(target_point))
        wanted=max(0,a.get_speed_limit()*.85)
        if speed_cap_kmh is not None:wanted=min(wanted,max(0,speed_cap_kmh))
        if self.speed_limit_kmh is not None:
            wanted = min(wanted, self.speed_limit_kmh)
        if source_only or (target_only and record.get('no_progress_s', 0) >= 25):
            wanted = min(wanted, 12.)
        if getattr(self, 'recovering', False):
            wanted = min(wanted, 6.) if choice or local_alignment else 0.
        reason='task_map_limit'
        box=bounds(record);centre=box_center_world(record)
        lanes = ((settle_lane,) if local_alignment else (self.source.lane_id, self.target))
        yellow = record.setdefault('task_yellow_decisions', {})
        signals_checked = set()
        applied_constraint = None
        heading = observed(record, 'transform').get_forward_vector()
        for lane in lanes:
            stop=signals.stops.get((self.source.road_id,lane))
            if not stop:continue
            sid = stop['signal_id']
            signals_checked.add(sid)
            color=str(signals.lights[sid].get_state())
            dot = heading.x*stop['dx'] + heading.y*stop['dy']
            cross = heading.x*stop['dy'] - heading.y*stop['dx']
            extent = abs(dot)*box.extent.x + abs(cross)*box.extent.y
            distance=-((centre.x-stop['x'])*stop['dx']+(centre.y-stop['y'])*stop['dy'])-extent
            if must_stop_for_signal(yellow, sid, color, distance, ego_speed):
                cap=math.sqrt(max(0,4*(distance-1)))*3.6
                if cap <= wanted:
                    wanted=cap
                    reason='task_yellow_braking' if color == 'Yellow' else 'task_red_braking'
                    applied_constraint=dict(signal_id=sid, distance_m=distance)
        for sid in list(yellow):
            if sid not in signals_checked:
                yellow.pop(sid)
        can_cancel = wp.lane_id == self.source.lane_id and record.get('lateral_stable')
        target_key = (wp.road_id, self.target)
        lane_keys = {(wp.road_id, lane) for lane in lanes}
        for other in neighbors:
            if other is record:
                continue
            occupancy = other.get('sweep_occupancy') or {}
            other_lane = other.get('last_lane')
            in_lane = other_lane in lane_keys
            in_sweep = occupancy.get('road') == wp.road_id and any(
                lane in lanes for lane in occupancy.get('lanes', ()))
            if not (in_lane or in_sweep):
                continue
            pos=observed(other, 'location')
            along=(pos.x-loc.x)*forward.x+(pos.y-loc.y)*forward.y
            if abs(pos.z-loc.z)>2:
                continue
            gap=abs(along)-box.extent.x-bounds(other).extent.x
            ov=observed(other, 'velocity')
            neighbor_speed=max(0,ov.x*forward.x+ov.y*forward.y)
            if not source_only and can_cancel and (other_lane == target_key or (in_sweep and self.target in occupancy['lanes'])):
                braking = rear_braking_metrics(neighbor_speed, ego_speed, gap) if along <= 0 else {}
                if braking.get('braking_level') == 'hard' or gap < 3:
                    record['task_abort_gap'] = dict(
                        blocking_vehicle_id=other['row']['vehicle_id'], bumper_gap_m=gap,
                        ego_speed_mps=ego_speed, neighbor_speed_mps=neighbor_speed,
                        neighbor_behind=along <= 0, **braking)
                    return None, False, 'task_target_gap_closed'
            if along <= 0 or choice:
                continue
            cap=max(0,min(neighbor_speed+(gap-3)/2,math.sqrt(max(0,4*(gap-3)))))*3.6
            if cap<wanted:
                wanted=cap
                reason='task_front_gap'
                applied_constraint=dict(vehicle_id=other['row']['vehicle_id'], gap_m=gap)
        record['lane_task_control'] = dict(reason=reason, cap_kmh=wanted, constraint=applied_constraint,
                                           reference_lane=settle_lane, returning_to_source=source_only,
                                           recovery_clearance_checked=choice is not None)
        control=self.controller.run_step(wanted,target_wp)
        if wanted<.1:control.throttle=0;control.brake=1
        yaw=abs((observed(record, 'transform').rotation.yaw-wp.transform.rotation.yaw+180)%360-180)
        stable=wp.lane_id==settle_lane and loc.distance(wp.transform.location)<.35 and yaw<3
        if stable:
            if self.stable_since is None:self.stable_since=now
        else:self.stable_since=None
        done=self.stable_since is not None and now-self.stable_since>=.5
        return control,done and not source_only,reason
