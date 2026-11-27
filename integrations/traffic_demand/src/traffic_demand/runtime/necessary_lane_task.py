"""Experimental bounded necessary-lane task; not enabled in the long runner."""
import math


class NecessaryLaneTask:
    """Separate execution evidence from permissions and request delivery.

    Targets can be constructed before reaching the approach. Distances and
    times are conservative estimates, not access to TM's private buffer.
    The caller retains physical occupancy protection and native signals.
    """
    def __init__(self, road, lanes):
        self.road, self.lanes = road, tuple(lanes)
        self.index = 0
        self.state = 'waiting'
        self.requested_s = None
        self.request_location = None
        self.request_change_over = None
        self.cooldown_anchor = None
        self.stable_since = None
        self.reason = None
        self.history = []
        self.motion_seen = False
        self.last_step_s = None
        self.request_active_s = 0.0
        self.execution_anchor = None

    def _state(self, state, now, reason):
        if (self.state, self.reason) != (state, reason):
            self.history.append(dict(sim_s=now,state=state,reason=reason,index=self.index))
        self.state, self.reason = state, reason

    def step(self, now, road, lane, x, y, yaw_error, offset, speed,
             legal_distance, gap_safe, red_wait_s=None, stop_distance=None,
             forward_x=1.0, forward_y=0.0, green_remaining_s=None):
        dt = 0 if self.last_step_s is None else max(0,now-self.last_step_s)
        self.last_step_s = now
        if self.state in ('failed','complete'):
            return None
        if road != self.road:
            self._state('failed',now,'left_task_road')
            return None
        target = self.lanes[self.index]
        stable = lane == target and abs(offset)<.35 and abs(yaw_error)<3
        if stable:
            if self.stable_since is None:self.stable_since=now
            if now-self.stable_since >= .5:
                self.index += 1
                self.stable_since=None
                # TM's buffer-front waypoint and quantization are private.
                # Use observed stable completion as the conservative anchor;
                # the theoretical change-over point is diagnostic only.
                self.cooldown_anchor=(x,y)
                self.requested_s=None
                self.motion_seen=False
                self.request_active_s=0.0
                self.execution_anchor=None
                if self.index == len(self.lanes):
                    self._state('complete',now,'all_targets_observed')
                else:self._state('waiting',now,'next_adjacent_target')
                return None
        else:self.stable_since=None
        if self.requested_s is not None:
            self.motion_seen = self.motion_seen or lane == target or abs(yaw_error)>3 or abs(offset)>.3
            red_stop = (red_wait_s is not None and red_wait_s > 0 and speed < .5
                        and stop_distance is not None and stop_distance < 25)
            if not red_stop:self.request_active_s+=dt
            if self.motion_seen:
                if self.execution_anchor is None or math.hypot(x-self.execution_anchor[0],y-self.execution_anchor[1])>=1:
                    self.execution_anchor=(x,y,now)
                if red_stop:
                    self._state('executing',now,'red_paused_keep_physical_protection')
                    self.execution_anchor=(x,y,now)
                elif now-self.execution_anchor[2]>30:
                    self._state('failed',now,'execution_stalled_keep_physical_protection')
                else:self._state('executing',now,'observed_lateral_or_target')
            elif self.request_active_s>=10:
                self._state('failed',now,'request_not_executed')
            return None
        remaining=len(self.lanes)-self.index
        cooldown=max(10,10*speed) if self.cooldown_anchor else 0
        travelled=math.hypot(x-self.cooldown_anchor[0],y-self.cooldown_anchor[1]) if self.cooldown_anchor else 0
        reserve=remaining*20+max(0,remaining-1)*max(10,10*speed)+max(0,cooldown-travelled)
        # A speed-dependent future cooldown is uncertain, not proof of
        # infeasibility. Reject only the short geometric task budget here;
        # enforce the measured/predicted cooldown separately after each move.
        if legal_distance<remaining*20+5:
            self._state('failed',now,'insufficient_legal_execution_budget')
            return None
        if self.cooldown_anchor and travelled<=cooldown:
            self._state('waiting',now,'tm_distance_cooldown_estimate')
            return None
        if red_wait_s and stop_distance is not None and stop_distance<max(20,speed*5):
            self._state('waiting',now,'red_queue_blocks_completion_window')
            return None
        if (green_remaining_s is not None and green_remaining_s < 6 and
                stop_distance is not None and stop_distance < max(20,speed*6)):
            self._state('waiting',now,'green_tail_too_short_for_settling')
            return None
        if not gap_safe:
            self._state('waiting',now,'unconfirmed_front_rear_gap')
            return None
        if abs(yaw_error)>=3 or abs(offset)>=.35:
            self._state('waiting',now,'source_not_stable')
            return None
        self.requested_s=now
        self.request_active_s=0.0
        self.request_location=(x,y)
        change_over=max(5.0,min(20.0,1.5*speed))
        self.request_change_over=(x+change_over*forward_x,y+change_over*forward_y)
        self._state('requested',now,'single_delivery_wait_for_execution')
        return target
