"""Opt-in adjacent-lane execution using CARLA's bundled VehiclePIDController.

Experimental. Caller owns handing back to TM and restoring route guidance.
"""
import math
from types import SimpleNamespace
from .lane_task_path import adjacent_path
from .frame_state import bounds, box_center_world, observed
from .lane_change_coordinator import rear_braking_metrics


class LaneTaskDriver:
    def __init__(self, actor, waypoint, target, api, controller_class):
        self.actor,self.source,self.target,self.api=actor,waypoint,target,api
        self.path=adjacent_path(waypoint,target,api)
        self.speed_limit_kmh = None
        if not self.path and actor.get_velocity().length() <= 4:
            self.path = adjacent_path(waypoint, target, api, length_m=16, tail_m=4,
                                      min_width_m=3.25)
            if self.path:
                self.speed_limit_kmh = 12
        if not self.path:raise ValueError('no legal adjacent execution path')
        self.controller=controller_class(actor,
            args_lateral=dict(K_P=1.95,K_D=.01,K_I=1.0,dt=.05),
            args_longitudinal=dict(K_P=1.0,K_D=0,K_I=.05,dt=.05),max_brake=1.0)
        self.phase='executing';self.stable_since=None

    def step(self, now, waypoint, record, neighbors, signals, speed_cap_kmh=None):
        a=self.actor;loc=observed(record, 'location');wp=waypoint
        if wp is None or wp.road_id!=self.source.road_id:
            return self.api.VehicleControl(brake=1),False,'left_execution_road'
        forward=self.source.transform.get_forward_vector()
        relative=(loc.x-self.source.transform.location.x)*forward.x+(loc.y-self.source.transform.location.y)*forward.y
        velocity = observed(record, 'velocity')
        speed = velocity.length()
        ego_speed = max(0, velocity.x*forward.x + velocity.y*forward.y)
        lookahead=max(3,min(6,speed*.5))
        index=min(len(self.path)-1,max(0,int(relative+lookahead)))
        target_wp=SimpleNamespace(transform=self.api.Transform(self.path[index]))
        wanted=max(0,a.get_speed_limit()*.85)
        if speed_cap_kmh is not None:wanted=min(wanted,max(0,speed_cap_kmh))
        if self.speed_limit_kmh is not None:
            wanted = min(wanted, self.speed_limit_kmh)
        reason='task_map_limit'
        box=bounds(record);centre=box_center_world(record)
        for lane in (self.source.lane_id,self.target):
            stop=signals.stops.get((self.source.road_id,lane))
            if not stop:continue
            color=str(signals.lights[stop['signal_id']].get_state())
            distance=-((centre.x-stop['x'])*stop['dx']+(centre.y-stop['y'])*stop['dy'])-box.extent.x
            if color=='Red' and distance>-1:
                cap=math.sqrt(max(0,4*(distance-1)))*3.6
                if cap<wanted:wanted=cap;reason='task_red_braking'
        can_cancel = wp.lane_id == self.source.lane_id and record.get('lateral_stable')
        source_key = (wp.road_id, self.source.lane_id)
        target_key = (wp.road_id, self.target)
        for other in neighbors:
            if other is record:
                continue
            occupancy = other.get('sweep_occupancy') or {}
            other_lane = other.get('last_lane')
            lanes = (self.source.lane_id, self.target)
            in_lane = other_lane == source_key or other_lane == target_key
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
            if can_cancel and (other_lane == target_key or (in_sweep and self.target in occupancy['lanes'])):
                braking = rear_braking_metrics(neighbor_speed, ego_speed, gap) if along <= 0 else {}
                if braking.get('braking_level') == 'hard' or gap < 3:
                    record['task_abort_gap'] = dict(
                        blocking_vehicle_id=other['row']['vehicle_id'], bumper_gap_m=gap,
                        ego_speed_mps=ego_speed, neighbor_speed_mps=neighbor_speed,
                        neighbor_behind=along <= 0, **braking)
                    return None, False, 'task_target_gap_closed'
            if along <= 0:
                continue
            cap=max(0,min(neighbor_speed+(gap-3)/2,math.sqrt(max(0,4*(gap-3)))))*3.6
            if cap<wanted:wanted=cap;reason='task_front_gap'
        control=self.controller.run_step(wanted,target_wp)
        if wanted<.1:control.throttle=0;control.brake=1
        yaw=abs((observed(record, 'transform').rotation.yaw-wp.transform.rotation.yaw+180)%360-180)
        stable=wp.lane_id==self.target and loc.distance(wp.transform.location)<.35 and yaw<3
        if stable:
            if self.stable_since is None:self.stable_since=now
        else:self.stable_since=None
        done=self.stable_since is not None and now-self.stable_since>=.5
        return control,done,reason
