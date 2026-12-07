"""Request necessary TM lane changes in legal free gaps, without spline timing."""
from functools import partial
import math
from .lane_change_coordinator import has_priority, intent, rear_braking_metrics
from .frame_state import observed, SpeedCommands, bounds, speed_limit, box_center_world
from .gap_negotiation import lane_window

_speed_commands = {}
SWEEP_COURTESY_STOP_LIMIT_S = 3.0
SWEEP_COURTESY_RESET_DISTANCE_M = 3.0

def set_speed(tm, actor, target_speed, reduction=0):
    """None follows the current map limit; explicit targets remain km/h."""
    _speed_commands[id(actor)] = (target_speed, reduction)
    if target_speed is None:
        tm.vehicle_percentage_speed_difference(actor, reduction)
    else:
        tm.set_desired_speed(actor, target_speed * (1 - reduction / 100.0))


def update_occupancy(record, waypoint, now):
    if waypoint is None or waypoint.is_junction:
        record.pop('sweep_occupancy', None)
        record.pop('lateral_contained', None)
        return
    actor = record['actor']
    location = observed(record, 'location')
    transform = observed(record, 'transform')
    forward = waypoint.transform.get_forward_vector()
    yaw = abs((transform.rotation.yaw-waypoint.transform.rotation.yaw+180)%360-180)
    angle = math.radians(yaw)
    box = bounds(record)
    extent = box.extent
    if hasattr(box, 'location'):
        location = box_center_world(record)
    width = abs(math.cos(angle))*extent.y+abs(math.sin(angle))*extent.x
    dx, dy = location.x-waypoint.transform.location.x, location.y-waypoint.transform.location.y
    lateral = dx*forward.y-dy*forward.x
    velocity = observed(record, 'velocity')
    lateral_speed = abs(velocity.x*forward.y-velocity.y*forward.x)
    contained = abs(lateral)+width <= waypoint.lane_width/2-.15
    record['lateral_contained'] = contained
    stable = contained and yaw < 3 and lateral_speed < .15
    if stable:
        record.setdefault('lateral_stable_since', now)
    else:
        record.pop('lateral_stable_since', None)
    record['lateral_stable'] = stable and now-record.get('lateral_stable_since', now) >= .5
    if not record['lateral_stable']:
        lanes = [waypoint.lane_id]
        for neighbor in (waypoint.get_left_lane(), waypoint.get_right_lane()):
            if neighbor is None or neighbor.road_id != waypoint.road_id or neighbor.lane_id*waypoint.lane_id <= 0:
                continue
            centre = neighbor.transform.location
            offset = (centre.x-waypoint.transform.location.x)*forward.y-(centre.y-waypoint.transform.location.y)*forward.x
            if abs(lateral-offset) < width+neighbor.lane_width/2+.15:
                lanes.append(neighbor.lane_id)
        record['sweep_occupancy'] = dict(road=waypoint.road_id, lanes=lanes)
    else:
        record.pop('sweep_occupancy', None)


def maintain_request(record, waypoint, tm, now, target_speed, log, invalid=False):
    """Release obsolete logical claims even when route planning is suspended.

    Actual footprint protection is updated separately and is never released
    by this function. Route violations remain recorded by the monitor.
    """
    pending = record.get('lane_change_request')
    old_intent = record.get('lane_change_intent')
    claim = pending or old_intent
    stale = claim and (invalid or waypoint is None or waypoint.is_junction or
                       waypoint.road_id != claim.get('road'))
    if stale:
        for key in ('lane_change_request', 'lane_change_intent', 'gap_assist_request',
                    'lane_change_wait_started', 'lane_change_waiting', 'wait_reported',
                    'lane_change_speed_limited'):
            record.pop(key, None)
        record['lane_change_reservation_state'] = 'aborted'
        record['speed_reason'] = 'cruise'
        set_speed(tm, record['actor'], target_speed)
        log.event(now, 'lane_change_claim_released', vehicle_id=record['row']['vehicle_id'],
                  reason='route_invalid' if invalid else 'left_claim_road')


def prepare_intents(active, now):
    """Publish all feasible-stage intentions before any vehicle arbitrates."""
    for record in active.values():
        wp = record.get('frame_waypoint')
        progress = record['progress']
        if (record.get('frame_invalid') or wp is None or wp.is_junction or
                progress.stage_index < 0 or now < record.get('junction_exit_until', -1)):
            record.pop('lane_change_intent', None)
            continue
        stage = progress.stages[progress.stage_index]
        if stage['key'] != ('road', wp.road_id):
            record.pop('lane_change_intent', None)
            continue
        n = progress.lane_obligations[progress.stage_index]
        target = stage['lanes'][min(n, len(stage['lanes'])-1)]
        if target == wp.lane_id:
            record.pop('lane_change_intent', None)
            continue
        target = wp.lane_id + (1 if target > wp.lane_id else -1)
        record['lane_change_intent'] = intent(record, wp.road_id, wp.lane_id, target, now)


def _waiting(record, now, log):
    since = record.setdefault('lane_change_wait_started', now)
    if now-since >= 30 and not record.get('wait_reported'):
        record['wait_reported'] = True
        log.event(now, 'lane_change_wait_stagnation', vehicle_id=record['row']['vehicle_id'],
                  blocking_vehicle_id=record.get('lane_change_blocker'), action='recheck_legal_gap')
    # Preserve the acceptance contract; do not silently erase a blocked trip.
    if now-since >= 180:
        record['lane_change_timeout'] = True


def request_change(record, waypoint, active, tm, now, target_speed, log, carla,
                   speed_reduction_pct=15, ready_requests=None):
    monitor = record['progress']
    if waypoint is None or waypoint.is_junction or monitor.stage_index < 0:
        record.pop('gap_assist_request', None)
        return
    # Keep the vehicle stable for one second after clearing a junction before
    # attempting a movement-required exit-lane change.
    if now < record.get('junction_exit_until', -1):
        record.pop('gap_assist_request', None)
        return
    if 'junction_exit_until' in record:
        record.pop('junction_exit_until')
        if record.pop('lane_change_speed_limited', False) or record.get('lane_change_waiting'):
            record['speed_reason'] = 'cruise'
            set_speed(tm, record['actor'], target_speed)
        record.pop('lane_change_waiting', None)
        record.pop('lane_change_wait_started', None)
        # Resume requests on the following tick, after restoring cruise policy.
        return
    if 'frame_sample' not in record:
        update_occupancy(record, waypoint, now)
    pending = record.get('lane_change_request')
    if pending and pending.get('source') is not None:
        if waypoint.road_id != pending['road']:
            record['lane_change_reservation_state'] = 'aborted'
            record.pop('lane_change_request', None)
        elif waypoint.lane_id == pending['target'] and record.get('lateral_stable'):
            log.event(now, 'lane_change_completed', vehicle_id=record['row']['vehicle_id'],
                      road_id=pending['road'], target_lane=pending['target'])
            record['lane_change_reservation_state'] = 'completed'
            record.pop('lane_change_request', None)
            record.pop('lane_change_intent', None)
            record['speed_reason'] = 'cruise'
            set_speed(tm, record['actor'], target_speed)
            record.pop('lane_change_speed_limited', None)
        else:
            actor = record['actor']
            location = observed(record, 'location')
            # Reproject the source centre at the CURRENT station. This avoids
            # mistaking forward travel along a curved road for lateral motion.
            source_wp = waypoint
            if waypoint.lane_id != pending['source']:
                neighbors = (waypoint.get_left_lane(), waypoint.get_right_lane())
                source_wp = next((w for w in neighbors if w is not None and
                                  w.road_id == pending['road'] and w.lane_id == pending['source']), None)
            lateral = 0.0
            if source_wp is not None:
                forward = source_wp.transform.get_forward_vector()
                centre = source_wp.transform.location
                lateral = ((location.x-centre.x)*forward.y -
                           (location.y-centre.y)*forward.x)*pending.get('lateral_sign', 1)
            moving = (waypoint.lane_id == pending['target'] or
                      lateral > max(.3, pending.get('initial_lateral', 0) + .3))
            pending['motion_samples'] = pending.get('motion_samples', 0)+1 if moving else 0
            if pending['motion_samples'] >= 2 and not pending.get('started'):
                pending['started'] = True
                log.event(now, 'lane_change_started', vehicle_id=record['row']['vehicle_id'],
                          road_id=pending['road'], source=pending['source'], target=pending['target'])
            if pending.get('started'):
                record.pop('gap_assist_request', None)
                pending['phase'] = 'settling' if waypoint.lane_id == pending['target'] else 'executing'
                record['lane_change_reservation_state'] = 'executing'
                record['speed_reason'] = pending['phase']
                set_speed(tm, actor, target_speed, speed_reduction_pct)
                record['lane_change_speed_limited'] = True
                record['lane_change_waiting'] = False
                if now-pending['time'] >= 30 and not pending.get('reported_stall'):
                    pending['reported_stall'] = True
                    log.event(now, 'lane_change_stalled', vehicle_id=record['row']['vehicle_id'],
                              road_id=pending['road'], source=pending['source'], target=pending['target'])
                return
            # No observed lateral motion: keep checking legal gaps and the
            # road-end guard. A sent command is NOT an execution confirmation.
            if now-pending['time'] >= 10 and not record.get('lane_task_control_active'):
                log.event(now, 'lane_change_request_expired', vehicle_id=record['row']['vehicle_id'],
                          road_id=pending['road'], target_lane=pending['target'])
                record['last_request_s'] = pending['time']
                record.pop('lane_change_request', None)
                record['lane_change_reservation_state'] = 'requested'
            else:
                record['lane_change_reservation_state'] = 'committed'
    stage = monitor.stages[monitor.stage_index]
    if stage['key'] != ('road', waypoint.road_id):
        return
    actor = record['actor']
    n = monitor.lane_obligations[monitor.stage_index]
    executing = bool(record.get('lane_change_request', {}).get('started'))
    remaining = abs(monitor.points[stage['last']]['s']-waypoint.s)
    # Do not let TM start an unrelated overtaking maneuver while a required
    # change is executing, or where there is no room to return before a turn.
    automatic = False
    if record.get('automatic_lane_change_enabled') != automatic:
        tm.auto_lane_change(record['actor'], automatic)
        record['automatic_lane_change_enabled'] = automatic
    if n >= len(stage['lanes']) and waypoint.lane_id == stage['lanes'][-1]:
        record.pop('gap_assist_request', None)
        record.pop('lane_change_intent', None)
        if record.get('lane_change_reservation_state') == 'executing':
            record['lane_change_reservation_state'] = 'completed'
        record.pop('lane_change_wait_started', None)
        actor = record['actor']
        centered = observed(record, 'location').distance(waypoint.transform.location) < .5
        aligned = abs((observed(record, 'transform').rotation.yaw-waypoint.transform.rotation.yaw+180)%360-180) < 15
        if not centered or not aligned:
            return
        waiting = record.pop('lane_change_waiting', False)
        limited = record.pop('lane_change_speed_limited', False)
        if waiting or limited:
            record['speed_reason'] = 'cruise'
            set_speed(tm, record['actor'], target_speed)
        return
    # Keep the last assistance decision between 5 Hz planning updates.
    # Geometry/lifecycle checks above and sweep protection still run every tick.
    if now+1e-8 < record.get('next_gap_check_s', -1):
        return
    record['next_gap_check_s'] = now+.2
    record.pop('gap_assist_request', None)
    target = stage['lanes'][min(n, len(stage['lanes'])-1)]
    if abs(target-waypoint.lane_id) > 1:
        target = waypoint.lane_id + (1 if target > waypoint.lane_id else -1)
    actor = record['actor']
    if now >= record.get('window_check_after', -1):
        velocity = observed(record, 'velocity')
        window = lane_window(waypoint, stage, n, math.hypot(velocity.x, velocity.y), carla)
        record['lane_window'] = window
        record['lane_window_key'] = (monitor.stage_index, waypoint.road_id, waypoint.lane_id)
        record['window_check_after'] = now + .5
    proposed = intent(record, waypoint.road_id, waypoint.lane_id, target, now)
    record['lane_change_intent'] = proposed
    record.setdefault('lane_change_reservation_state', 'requested')
    if target == waypoint.lane_id:
        return
    # Recompute the persistent policy even after an old zero-speed hold.
    record['speed_reason'] = 'required_lane_change'
    set_speed(tm, actor, target_speed, speed_reduction_pct)
    record['lane_change_speed_limited'] = True
    location = observed(record, 'location')
    velocity = observed(record, 'velocity')
    yaw_error = abs((observed(record, 'transform').rotation.yaw-waypoint.transform.rotation.yaw+180)%360-180)
    if now >= record.get('window_check_after', -1):
        velocity = observed(record, 'velocity')
        window = lane_window(waypoint, stage, n, math.hypot(velocity.x, velocity.y), carla)
        record['lane_window'] = window
        record['lane_window_key'] = (monitor.stage_index, waypoint.road_id, waypoint.lane_id)
        record['window_check_after'] = now+1
        if window and window['urgent'] and not record.get('window_urgent_reported'):
            log.event(now, 'lane_window_urgent', vehicle_id=record['row']['vehicle_id'], **window)
            record['window_urgent_reported'] = True
    window = record.get('lane_window')
    reason = 'stabilizing_in_source_lane'
    blocker = None
    direction = None
    neighbor = forward = None
    if location.distance(waypoint.transform.location) < .5 and yaw_error < 3:
        reason = 'adjacent_lane_unavailable'
        for side, right in [('Left', False), ('Right', True)]:
            neighbor = waypoint.get_left_lane() if side == 'Left' else waypoint.get_right_lane()
            if (neighbor is None or neighbor.lane_id != target or neighbor.road_id != waypoint.road_id
                    or neighbor.lane_type != carla.LaneType.Driving or neighbor.is_junction):
                continue
            forward = waypoint.transform.get_forward_vector()
            other_forward = neighbor.transform.get_forward_vector()
            if forward.x*other_forward.x+forward.y*other_forward.y < .99:
                continue
            if not int(waypoint.lane_change) & int(getattr(carla.LaneChange, side)):
                reason = 'marking_not_permitted'
                break
            if record.get('lane_task_rank') is not None:
                slow = math.hypot(velocity.x, velocity.y) <= 4
                if remaining < (20 if slow else 45):
                    reason = 'insufficient_execution_length'
                    break
            reason = 'target_lane_gap'
            safe = True
            radius = 2*(math.hypot(velocity.x, velocity.y)+getattr(active, 'max_speed', 30))+20
            candidates = active.neighbors(record, radius) if hasattr(active, 'neighbors') else active.values()
            for other in candidates:
                if other is record or not other['actor'].is_alive:
                    continue
                other_actor = other['actor']
                pos, vel = observed(other, 'location'), observed(other, 'velocity')
                dx, dy = pos.x-neighbor.transform.location.x, pos.y-neighbor.transform.location.y
                along = dx*forward.x+dy*forward.y
                lateral_signed = dx*forward.y-dy*forward.x
                lateral = abs(lateral_signed)
                source_dx = waypoint.transform.location.x-neighbor.transform.location.x
                source_dy = waypoint.transform.location.y-neighbor.transform.location.y
                source_lateral = source_dx*forward.y-source_dy*forward.x
                half_width = bounds(record).extent.y+bounds(other).extent.y+.5
                in_swept_corridor = (min(0, source_lateral)-half_width < lateral_signed <
                                     max(0, source_lateral)+half_width)
                closing = ((velocity.x-vel.x)*forward.x+(velocity.y-vel.y)*forward.y) * (1 if along >= 0 else -1)
                clearance = bounds(record).extent.x+bounds(other).extent.x+3+max(0, closing)*2
                reservation = other.get('lane_change_request', {})
                reserved = (reservation.get('road') == waypoint.road_id and
                            reservation.get('target') == target and
                            (reservation.get('started', False) or now-reservation.get('time', -100) < 10))
                if reserved and abs(pos.z-location.z) < 2 and abs(along) < clearance:
                    safe = False
                    reason = 'target_gap_reserved'
                    blocker = other.get('row', {}).get('vehicle_id')
                    break
                # force_lane_change bypasses TM's normal collision decision:
                # protect the source lane too, throughout the lateral sweep.
                in_target_lane = lateral < neighbor.lane_width/2+bounds(other).extent.y
                ego_speed = max(0, velocity.x*forward.x+velocity.y*forward.y)
                other_speed = max(0, vel.x*forward.x+vel.y*forward.y)
                gap = abs(along)-bounds(record).extent.x-bounds(other).extent.x
                same_level = abs(pos.z-location.z) < 2
                rear = same_level and in_target_lane and along < 0
                braking = rear_braking_metrics(other_speed, ego_speed, gap) if rear else {}
                risk = braking.get('braking_level') == 'hard'
                source_hazard = in_swept_corridor and (along >= 0 or closing > .5 or
                    gap < 1)
                gap_blocked = same_level and (in_target_lane or source_hazard) and abs(along) < clearance
                if risk or gap_blocked:
                    reason = 'rear_braking_risk' if risk else (
                        'target_lane_gap' if in_target_lane else 'source_lane_gap')
                    blocker = other.get('row', {}).get('vehicle_id')
                    signature = (waypoint.road_id, waypoint.lane_id, target)
                    attempt = record.get('low_speed_merge_attempt')
                    if (not attempt or attempt['signature'] != signature
                            or abs(waypoint.s-attempt['station']) > 5):
                        attempt = dict(signature=signature, station=waypoint.s, since=now,
                                       checks=0, next_count=now)
                        record['low_speed_merge_attempt'] = attempt
                    if now >= attempt['next_count']:
                        attempt['checks'] += 1
                        attempt['next_count'] = now+4
                    eligible = (
                        record.get('lane_task_rank') is not None
                        and math.hypot(velocity.x, velocity.y) <= 5/3.6
                        and math.hypot(vel.x, vel.y) <= 5/3.6
                        and (attempt['checks'] > 5 or now-attempt['since'] >= 20))
                    allow = (eligible and rear and not reserved
                             and gap >= 3 and braking.get('braking_level') == 'mild')
                    if reason in ('target_lane_gap', 'rear_braking_risk'):
                        event_key = (signature, blocker, reason, allow)
                        record['last_lane_gap'] = dict(sim_s=now, road_id=waypoint.road_id,
                                                      source_lane=waypoint.lane_id, target_lane=target,
                                                      bumper_gap_m=gap, other_behind=along < 0,
                                                      closing_speed_mps=closing, blocker=blocker, reason=reason)
                        previous = record.get('gap_diagnostic')
                        if previous is None or previous[0] != event_key or now-previous[1] >= 2:
                            record['gap_diagnostic'] = (event_key, now)
                            log.event(now, 'lane_change_gap_check',
                                      vehicle_id=record['row']['vehicle_id'],
                                      blocking_vehicle_id=blocker, road_id=waypoint.road_id,
                                      source_lane=waypoint.lane_id, target_lane=target,
                                      station_m=waypoint.s, reason=reason,
                                      bumper_gap_m=gap, required_gap_m=3+max(0, closing)*2,
                                      ego_speed_mps=ego_speed, other_speed_mps=other_speed,
                                      closing_speed_mps=closing, other_behind=along < 0,
                                      same_location_checks=attempt['checks'],
                                      same_location_wait_s=now-attempt['since'],
                                      decision='allow_low_speed_merge' if allow else 'reject',
                                      **braking)
                    if allow:
                        continue
                    safe = False
                    break
            if safe:
                direction = right
                reason = 'requested'
            break
    if direction is None:
        record.pop('lane_change_ready', None)
    else:
        record['lane_change_ready'] = (waypoint.road_id, waypoint.lane_id, target, now)
        proposed['require_ready_contenders'] = True
    complete = partial(_complete_request, record, waypoint, tm, now, target_speed, log,
                       speed_reduction_pct, remaining, target, location, yaw_error,
                       neighbor, forward, direction, reason, blocker)
    if direction is None:
        complete((True, None))
    elif ready_requests is None:
        complete(has_priority(record, active, proposed, now))
    else:
        ready_requests.append((record, proposed, complete))


def request_lane_changes(records, frame, tm, now, target_speed, log, carla, speed_reduction_pct):
    """Publish gap checks and decide priority before submitting any new claim."""
    ready_requests = []
    for record in records:
        if not record.get('frame_invalid'):
            request_change(record, record.get('frame_waypoint'), frame, tm, now, target_speed, log, carla,
                           speed_reduction_pct, ready_requests)
    decisions = [(complete, has_priority(record, frame, proposed, now))
                 for record, proposed, complete in ready_requests]
    for complete, decision in decisions:
        complete(decision)


def _complete_request(record, waypoint, tm, now, target_speed, log, speed_reduction_pct,
                      remaining, target, location, yaw_error, neighbor, forward,
                      direction, reason, blocker, decision):
    priority, competitor = decision
    if not priority:
        direction = None
        reason = 'yielding_right_priority'
        blocker = competitor.get('row', {}).get('vehicle_id')
        record['speed_reason'] = 'priority_yield'
        record['lane_change_waiting'] = True
    actor = record['actor']
    monitor = record['progress']
    record['lane_change_blocker'] = blocker
    record['gap_assist_request'] = (dict(road=waypoint.road_id, source=waypoint.lane_id, target=target)
                                    if reason in ('target_lane_gap', 'source_lane_gap', 'rear_braking_risk') else None)
    pending = record.get('lane_change_request')
    # TM may reject a request during its distance-based lane-change cooldown.
    # Retry at bounded intervals and center before the next adjacent change.
    gap_opened = direction is not None and record.get('lane_change_gap_blocked', False)
    record['lane_change_gap_blocked'] = direction is None
    if pending and not pending.get('started') and now-pending['time'] >= 5 and not pending.get('unexecuted_logged'):
        pending['unexecuted_logged'] = True
        log.event(now, 'lane_change_not_started', vehicle_id=record['row']['vehicle_id'],
                  road_id=waypoint.road_id, target_lane=target)
    # No permanent retry cap: progress, a newly available gap, or a slow
    # stationary retry can justify another request. Always recheck safety.
    retry = (pending is None or pending['target'] != target or
             (now-pending['time'] >= 2 and
              (abs(waypoint.s-pending.get('station_s', waypoint.s)) >= 10 or gap_opened)) or
             now-pending['time'] >= 10)
    if direction is not None:
        record['lane_change_waiting'] = False
    if direction is not None and retry and not record.get('lane_task_control_active'):
        record['lane_change_sequence'] = record.get('lane_change_sequence', 0)+1
        if tm.force_lane_change(actor, direction) is False:
            record.pop('lane_change_request', None)
            record['lane_change_reservation_state'] = 'requested'
            record['lane_change_state'] = (monitor.stage_index, target, 'path_unavailable')
            record['next_gap_check_s'] = now + 1.0
            record['lane_change_waiting'] = True
            if remaining < 30:
                record['speed_reason'] = 'road_end_hold'
                set_speed(tm, actor, 0)
            _waiting(record, now, log)
            return
        record['lane_change_request'] = dict(time=now, station_s=waypoint.s, target=target, source=waypoint.lane_id, road=waypoint.road_id, phase='requested',
            sequence=record['lane_change_sequence'], expires_s=now+10)
        source_lateral = ((waypoint.transform.location.x-neighbor.transform.location.x)*forward.y -
                          (waypoint.transform.location.y-neighbor.transform.location.y)*forward.x)
        lateral_sign = 1 if source_lateral < 0 else -1
        record['lane_change_request'].update(
            lateral_sign=lateral_sign,
            initial_lateral=((location.x-waypoint.transform.location.x)*forward.y -
                             (location.y-waypoint.transform.location.y)*forward.x)*lateral_sign)
        record['lane_change_reservation_state'] = 'committed'
        set_speed(tm, actor, target_speed, speed_reduction_pct)
        record['lane_change_waiting'] = False
        log.event(now, 'planned_lane_change_requested', vehicle_id=record['row']['vehicle_id'],
                  road_id=waypoint.road_id, from_lane=waypoint.lane_id, to_lane=target, station_s=waypoint.s)
    pending = record.get('lane_change_request')
    executing = (pending is not None and
                 (pending.get('started', False) or (pending.get('source') is None and
                  (yaw_error > 2 or location.distance(waypoint.transform.location) > .2))))
    if executing:
        record['lane_change_reservation_state'] = 'executing'
    if executing and record.get('lane_change_waiting'):
        set_speed(tm, actor, target_speed, speed_reduction_pct)
        record['lane_change_waiting'] = False
    # Hold at the road end only when a legal adjacent lane exists and the
    # planner has positively identified a temporary gap conflict.  A vehicle
    # that is still stabilizing in its source lane (or has no permitted
    # neighbor) must keep moving; otherwise it can enter a permanent
    # zero-speed self-lock and be removed by the runner's stagnation policy.
    road_end_gap_blocked = reason in ('target_lane_gap', 'source_lane_gap',
                                      'target_gap_reserved', 'rear_braking_risk')
    # Once an unexecuted request has expired while the car is still centered
    # in the source lane, continuing to hold at zero only reproduces the v7.1
    # self-lock.  Keep the historical stop for a live request and for an
    # explicit solid-marking decision.
    expired_stabilizing = (reason == 'stabilizing_in_source_lane'
                           and not record.get('lane_change_request'))
    if (direction is None and remaining < 30 and not executing
            and road_end_gap_blocked and not expired_stabilizing):
        record['speed_reason'] = 'road_end_hold'
        set_speed(tm, actor, 0)
        record['lane_change_waiting'] = True
    elif reason in ('adjacent_lane_unavailable', 'marking_not_permitted', 'insufficient_execution_length'):
        # Keep an explicit bounded failure clock, without creating a stationary
        # obstacle while waiting for a permanently forbidden lateral edge.
        record['lane_change_waiting'] = True
    if record.get('lane_change_waiting'):
        _waiting(record, now, log)
    else:
        record.pop('lane_change_wait_started', None)
        record.pop('wait_reported', None)
    state = (monitor.stage_index, target, reason)
    if record.get('lane_change_state') != state:
        record['lane_change_state'] = state
        log.event(now, 'planned_lane_change_state', vehicle_id=record['row']['vehicle_id'],
                  road_id=waypoint.road_id, target_lane=target, reason=reason, remaining_road_m=remaining,
                  blocking_vehicle_id=blocker)


def release_guards(active, tm):
    """Restore only the temporary governor command before normal tick updates."""
    for record in active.values():
        previous = record.pop('sweep_speed_restore', None)
        if previous is not None and record['actor'].is_alive:
            set_speed(tm, record['actor'], *previous)


def guard_sweeps(active, tm, now, target_speed, log):
    """Coordinate the trailing vehicle in both reserved lanes after all updates.

    This is a longitudinal speed governor, not a guarantee of collision-free
    lateral control. TM retains braking/steering and native light obedience.
    """
    caps = {}
    courtesy_stops = set()

    def propose(rear, cap, leader, executing, road):
        key = id(rear)
        if not executing and cap <= 0:
            courtesy_stops.add(key)
            location = observed(rear, 'location')
            stop = rear.get('sweep_courtesy_stop')
            if (stop is None or stop['road'] != road
                    or math.hypot(location.x-stop['x'], location.y-stop['y'])
                    >= SWEEP_COURTESY_RESET_DISTANCE_M):
                stop = dict(since=now, road=road, x=location.x, y=location.y, expired=False)
                rear['sweep_courtesy_stop'] = stop
            if now-stop['since'] >= SWEEP_COURTESY_STOP_LIMIT_S:
                if not stop['expired']:
                    stop['expired'] = True
                    log.event(now, 'lane_change_sweep_timeout',
                              vehicle_id=rear['row']['vehicle_id'], leader_vehicle_id=leader,
                              duration_s=now-stop['since'], road_id=road)
                return
        current = caps.get(key)
        if current is None or (cap, not executing, leader) < (current[1], not current[3], current[2]):
            caps[key] = (rear, cap, leader, executing)


    def reciprocal_priority(ego, other):
        """Return the winning record for a reciprocal lane-change pair.

        The planner already arbitrates these requests, but sweep protection
        runs after planning and used to ignore that decision.  Reapply the
        same right-side rule here so the guard cannot create a second,
        contradictory arbitration result.
        """
        a, b = ego.get('lane_change_intent'), other.get('lane_change_intent')
        if not a or not b or now-a.get('time', -1e9) > 10 or now-b.get('time', -1e9) > 10:
            return None
        if a.get('road') != b.get('road') or a.get('source') != b.get('target') or a.get('target') != b.get('source'):
            return None
        if a.get('right') != b.get('right'):
            return ego if a.get('right') else other
        aid = str(a.get('vehicle_id') or '')
        bid = str(b.get('vehicle_id') or '')
        return ego if aid < bid else other
    for record in active.values():
        if record.get('external_control') or 'crossed_tick' in record:
            continue
        occupancy = record.get('sweep_occupancy')
        executing = record.get('lane_change_reservation_state') == 'executing'
        request = (record.get('lane_change_request', {}) if executing else
                   record.get('gap_assist_request') or {})
        task_control = record.get('lane_task_control') or {}
        if executing and (record.get('lane_task_source_cleared')
                          or (record.get('lane_task_control_active') and task_control.get('returning_to_source')
                              and record.get('lateral_contained')
                              and record.get('last_lane') == (request.get('road'), request.get('source')))):
            # Final heading alignment uses the target lane only. The source
            # lane can resume once the body and remaining path have cleared it.
            continue
        if request.get('source') is None and occupancy and len(occupancy['lanes']) > 1:
            request = dict(road=occupancy['road'], source=occupancy['lanes'][0], target=occupancy['lanes'][-1])
            executing = True
        if request.get('source') is None:
            continue
        if not executing:
            live = record.get('lane_change_intent') or {}
            if (record.get('frame_invalid') or now-live.get('time', -1e9) > .25
                    or any(live.get(k) != request.get(k) for k in ('road', 'source', 'target'))):
                continue
        ego = record['actor']
        if not ego.is_alive:
            continue
        loc = observed(record, 'location')
        wp = record.get('previous_waypoint')
        if wp is None or wp.is_junction or wp.road_id != request['road']:
            continue
        forward = wp.transform.get_forward_vector()
        candidates = active.neighbors(record, 45) if hasattr(active, 'neighbors') else active.values()
        for other in candidates:
            car = other['actor']
            if (other is record or not car.is_alive or other.get('external_control')
                    or 'crossed_tick' in other):
                continue
            lanes = set((request['source'], request['target']))
            other_occupancy = other.get('sweep_occupancy') or {}
            if (other.get('last_lane') not in {(request['road'], lane) for lane in lanes}
                    and not (other_occupancy.get('road') == request['road']
                             and lanes.intersection(other_occupancy.get('lanes', [])))):
                continue
            pos = observed(other, 'location')
            if abs(pos.z-loc.z) > 2:
                continue
            along = (pos.x-loc.x)*forward.x + (pos.y-loc.y)*forward.y
            if abs(along) > 40:
                continue
            # Courtesy opens a gap in the target lane. TM follows the source-lane queue.
            if not executing and (along >= 0 or other.get('last_lane') != (request['road'], request['target'])):
                continue
            rear, front = (record, other) if along >= 0 else (other, record)
            early = record.get('early_gap_plan')
            if (not executing and early and early['expires_s'] > now and
                    early['rear_id'] == other.get('row', {}).get('vehicle_id') and along < 0):
                velocity = observed(other, 'velocity')
                current_speed = max(0,velocity.x*forward.x+velocity.y*forward.y)
                # Courtesy changes a speed target by at most 1m/s from the
                # current measured speed, never raises an existing lower cap.
                cap = max(early['rear_target_mps'], current_speed-1.0)*3.6
                propose(other, cap, record['row']['vehicle_id'], False, request['road'])
                continue
            winner = reciprocal_priority(rear, front)
            if winner is rear and not executing:
                # Priority arbitrates courtesy only; actual swept occupancy
                # remains a hard constraint even for the arbitration winner.
                continue
            rv, fv = observed(rear, 'velocity'), observed(front, 'velocity')
            rear_speed = max(0, rv.x*forward.x+rv.y*forward.y)
            front_speed = max(0, fv.x*forward.x+fv.y*forward.y)
            def projected_length(item):
                angle = math.radians(observed(item, 'transform').rotation.yaw-wp.transform.rotation.yaw)
                extent = bounds(item).extent
                return abs(math.cos(angle))*extent.x+abs(math.sin(angle))*extent.y
            gap = abs(along)-projected_length(record)-projected_length(other)
            closing = max(0, rear_speed-front_speed)
            if gap >= 3 + 2*closing:
                continue
            cap = max(0, min(front_speed, (gap-3)/2))*3.6
            propose(rear, cap, front['row']['vehicle_id'], executing, request['road'])
    for rear in active.values():
        key = id(rear)
        stop = rear.get('sweep_courtesy_stop')
        if key not in courtesy_stops and stop and not stop['expired']:
            rear.pop('sweep_courtesy_stop', None)
        if key in caps:
            continue
        leader = rear.pop('sweep_guard_leader', None)
        if leader is not None:
            reason = 'courtesy_timeout' if key in courtesy_stops else 'no_current_conflict'
            log.event(now, 'lane_change_sweep_released', vehicle_id=rear['row']['vehicle_id'],
                      leader_vehicle_id=leader, reason=reason)
    for rear, cap, leader, executing in caps.values():
        actor = rear['actor']
        previous = rear.get('speed_policy_command', _speed_commands.get(id(actor), (target_speed, 0)))
        base, reduction = previous
        limit = speed_limit(rear) if base is None else base
        cap = min(cap, max(0, limit*(1-reduction/100)))
        if not isinstance(tm, SpeedCommands):
            rear['sweep_speed_restore'] = previous
        if base is None:
            set_speed(tm, actor, None, 100*(1-cap/limit) if limit > 0 else 100)
        else:
            set_speed(tm, actor, cap)
        if rear.get('sweep_guard_leader') != leader:
            log.event(now, 'lane_change_sweep_yield', vehicle_id=rear['row']['vehicle_id'],
                      leader_vehicle_id=leader, target_speed_kmh=cap,
                      protection='active_sweep' if executing else 'courtesy')
        rear['sweep_guard_leader'] = leader
