"""Opt-in handoff of necessary lane moves; one control owner per actor/frame."""
from .frame_state import bounds
from .forward_safety import safely_aligned
from .lane_task_driver import LaneTaskDriver
from .dynamic_recovery import clear_lane_claim


REQUEST_LEASE_S = 15.0
TM_IDLE_PROTECTION_S = 82.0
TM_IDLE_SPEED_MPS = 0.8


def remaining_turns(record):
    monitor=record['progress']
    traversed=sum(stage['key'][0]=='junction' for stage in monitor.stages[:max(0,monitor.stage_index)])
    return [m['movement'].capitalize() for m in record['route_movements'][traversed:]]


class LaneTaskRuntime:
    def __init__(self,tm,world,active,signals,api,tm_port,log,controller_class,target_speed=None):
        self.tm,self.world,self.active,self.signals=tm,world,active,signals
        self.api,self.tm_port,self.log,self.controller_class=api,tm_port,log,controller_class
        self.drivers={};self.now=0
        self.stationary_brake = set()
        self.target_speed = target_speed
        self.protected = None

    def restore_tm(self, record, now):
        actor = record['actor']
        actor.set_autopilot(True, self.tm_port)
        self.tm.auto_lane_change(actor, False)
        self.tm.random_left_lanechange_percentage(actor, 0)
        self.tm.random_right_lanechange_percentage(actor, 0)
        self.tm.ignore_lights_percentage(actor, 0)
        self.tm.ignore_vehicles_percentage(actor, 0)
        diversion = record.get('diversion') or {}
        actions = diversion.get('tm_turns')
        if actions is not None:
            monitor = record['progress']
            traversed = sum(stage['key'][0] == 'junction'
                            for stage in monitor.stages[:max(0, monitor.stage_index)])
            self.tm.set_path(actor, [], False)
            self.tm.set_route(actor, actions[traversed:])
        elif diversion or record.get('replan_history') or any(
                m['movement'] == 'roundabout' for m in record['route_movements']):
            monitor = record['progress']
            remaining = monitor.points[monitor.index:]
            # Keep road transitions explicit when guiding through a ring.
            self.tm.set_route(actor, [])
            self.tm.set_path(actor, [
                self.api.Location(x=point['x'], y=point['y'], z=point['z'])
                for index, point in enumerate(remaining)
                if index % 3 == 0 or index == len(remaining) - 1
            ])
        else:
            self.tm.set_route(actor, remaining_turns(record))
        record.pop('last_submitted_speed', None)
        record.pop('tm_idle_since_s', None)
        record['tm_handoff_until'] = now + 1.0

    def handoff(self, record, now):
        if self.protected is not None and not safely_aligned(record):
            record['forward_handoff'] = True
            return False
        self.restore_tm(record, now)
        return True

    def protect_stationary_actor(self, record, now):
        idle_s = now - record['tm_idle_since_s']
        if (idle_s < TM_IDLE_PROTECTION_S or record['last_speed_mps'] >= .2
                or record.get('external_control') or 'crossed_tick' in record):
            return
        actor = record['actor']
        waypoint = record['frame_waypoint']
        if (actor.id in self.drivers or record.get('protected_path') or waypoint is None
                or record.get('lane_change_request')):
            return
        # A stopped vehicle may straddle an adjacent lane at a taper. Keep its
        # sweep occupancy while applying a longitudinal hold for one frame.
        actor.set_autopilot(False, self.tm_port)
        actor.apply_control(self.api.VehicleControl(brake=1.0))
        self.stationary_brake.add(actor.id)
        self.log.event(now, 'stationary_actor_protected', vehicle_id=record['row']['vehicle_id'],
                       lane=record['last_lane'], idle_s=idle_s, stopped_s=record['continuous_stopped_s'],
                       command=record.get('final_speed_command'), signal=record.get('signal_wait'),
                       lateral_stable=record.get('lateral_stable'), sweep_occupancy=record.get('sweep_occupancy'))

    def restore_stationary_actors(self, now):
        if not self.stationary_brake:
            return
        for actor_id in sorted(self.stationary_brake):
            record = self.active.get(actor_id)
            if record is not None and record['actor'].is_alive:
                restored = self.handoff(record, now)
                self.log.event(now, 'stationary_actor_tm_restored' if restored else 'stationary_actor_handoff_deferred',
                               vehicle_id=record['row']['vehicle_id'])
        self.stationary_brake.clear()

    def __getattr__(self,name):return getattr(self.tm,name)

    def force_lane_change(self,actor,right):
        if actor.id in self.drivers:
            return True
        if self.active[actor.id].get('forward_handoff'):
            return False
        if self.protected is not None and actor.id in self.protected.controllers:
            return False
        wp=self.world.get_map().get_waypoint(actor.get_location())
        target=wp.get_right_lane() if right else wp.get_left_lane()
        try:driver=LaneTaskDriver(actor,wp,target.lane_id,self.api,self.controller_class)
        except (ValueError,AttributeError):
            self.log.event(self.now,'lane_task_path_unavailable',actor_id=actor.id)
            return False
        actor.set_autopilot(False,self.tm_port)
        self.drivers[actor.id]=driver
        self.active[actor.id]['lane_task_control_active'] = True
        self.log.event(self.now,'lane_task_control_acquired',vehicle_id=self.active[actor.id]['row']['vehicle_id'],
                       road_id=wp.road_id,source=wp.lane_id,target=target.lane_id,s=wp.s)
        return True

    def prepare(self,now):
        self.now=now
        for actor_id, driver in self.drivers.items():
            record = self.active.get(actor_id)
            if record is not None:
                cleared = driver.source_lane_cleared(record)
                if cleared and not record.get('lane_task_source_cleared'):
                    self.log.event(now, 'lane_task_source_cleared', vehicle_id=record['row']['vehicle_id'],
                                   road_id=driver.source.road_id, source=driver.source.lane_id, target=driver.target)
                record['lane_task_source_cleared'] = cleared
        for record in self.active.values():
            waypoint = record.get('frame_waypoint')
            monitor = record['progress']
            if record.get('protected_path'):
                record.pop('lane_task_rank', None)
                continue
            if record['actor'].id in self.drivers or record.get('sweep_occupancy'):
                continue
            if (waypoint is None or waypoint.is_junction or monitor.stage_index < 0
                    or record.get('frame_invalid') or now < record.get('junction_exit_until', -1)):
                record.pop('lane_task_rank', None)
                continue
            stage = monitor.stages[monitor.stage_index]
            done = monitor.lane_obligations[monitor.stage_index]
            if (stage['key'] != ('road', waypoint.road_id) or done >= len(stage['lanes'])
                    or stage['lanes'][done] == waypoint.lane_id):
                record.pop('lane_task_rank', None)
                continue
            rank = record.get('lane_task_rank')
            if rank is None or record.get('lane_task_rank_road') != waypoint.road_id:
                record['lane_task_rank_road'] = waypoint.road_id
                record['lane_task_rank'] = (now, str(record['row']['vehicle_id']))
                record['lane_task_lease_started'] = now
                continue
            state = record.get('lane_change_state') or ()
            pending = record.get('lane_change_request') or {}
            if (not state or state[0] != monitor.stage_index
                    or state[-1] in ('yielding_right_priority', 'stabilizing_in_source_lane')
                    or pending.get('started') or now - record['lane_task_lease_started'] < REQUEST_LEASE_S):
                continue
            record.pop('lane_change_request', None)
            record.pop('lane_change_reservation_state', None)
            record.pop('early_gap_plan', None)
            record.pop('gap_assist_request', None)
            record['lane_task_rank'] = (now, rank[1])
            record['lane_task_lease_started'] = now
            self.log.event(now, 'lane_task_priority_requeued', vehicle_id=rank[1],
                           road_id=waypoint.road_id, reason=state[-1])

    def advance(self,now,frame):
        if not self.drivers:
            return
        for aid,driver in list(self.drivers.items()):
            if aid not in self.active or not driver.actor.is_alive:
                self.drivers.pop(aid,None);continue
            record=self.active[aid];command=record.get('final_speed_command') or {}
            if 'crossed_tick' in record or record.get('external_control'):
                self.drivers.pop(aid)
                record.pop('lane_task_control_active', None)
                continue
            base=command.get('target_kmh');base=driver.actor.get_speed_limit() if base is None else base
            cap=base*(1-command.get('reduction_pct',0)/100)
            wp = record.get('frame_waypoint')
            # A distant leader cannot lower the existing front-gap cap.
            wanted_mps = max(0, min(base*.85, cap))/3.6
            gap_horizon = max(2*wanted_mps, wanted_mps**2/4)
            rear_horizon = frame.max_speed + frame.max_speed**2/6
            radius = 3 + bounds(record).extent.x + frame.max_length + max(gap_horizon, rear_horizon)
            neighbors = frame.neighbors(record, max(45, radius))
            control,done,reason=driver.step(now,wp,record,neighbors,self.signals,cap)
            if control is not None:
                driver.actor.apply_control(control)
            if control is None or reason == 'left_execution_road':
                record['lane_task_control'] = dict(reason=reason, constraint=record.get('task_abort_gap'))
            # Release control only when the last footprint sample is lane-contained.
            stable = wp is not None and not wp.is_junction and record.get('lateral_stable')
            done = done and stable
            source_abort = (stable and driver.phase == 'returning_to_source'
                            and wp.road_id == driver.source.road_id
                            and wp.lane_id == driver.source.lane_id
                            and safely_aligned(record))
            road_abort = stable and reason == 'left_execution_road'
            unsafe_before_sweep = reason == 'task_target_gap_closed'
            if done or source_abort or road_abort or unsafe_before_sweep:
                restored = self.handoff(record, now)
                self.drivers.pop(aid)
                record.pop('lane_task_control_active', None)
                record.pop('task_yellow_decisions', None)
                record.pop('lane_task_source_cleared', None)
                record['lane_task_lease_started'] = now
                outcome = 'stable_in_target'
                if not done:
                    wait_started = record.get('lane_change_wait_started')
                    timeout = record.get('lane_change_timeout')
                    clear_lane_claim(record)
                    if wait_started is not None:
                        record['lane_change_wait_started'] = wait_started
                    if timeout:
                        record['lane_change_timeout'] = True
                    record['next_gap_check_s'] = now + 3
                    record['lane_task_retry_after_s'] = now + 3
                    record['speed_reason'] = 'lane_change_retry'
                    record['speed_policy_command'] = (self.target_speed, 0)
                    # The previous PID command may have applied full braking.
                    # Reapply the selected limit before the next synchronous tick.
                    if restored:
                        if command.get('target_kmh') is None:
                            self.tm.vehicle_percentage_speed_difference(driver.actor, command.get('reduction_pct', 0))
                        else:
                            self.tm.set_desired_speed(driver.actor, cap)
                    outcome = reason if unsafe_before_sweep else 'safe_source_abort' if source_abort else 'safe_road_abort'
                self.log.event(now,'lane_task_control_released',vehicle_id=record['row']['vehicle_id'],
                               reason=outcome, gap=record.pop('task_abort_gap', None))
