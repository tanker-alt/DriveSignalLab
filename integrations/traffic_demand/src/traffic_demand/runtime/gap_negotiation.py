"""Legal-window diagnostics and bounded upstream courtesy proposals."""
import math
from .frame_state import observed, bounds

def lane_window(waypoint, stage, completed, speed_mps, api):
    """Budget remaining adjacent moves before the first forbidden marking.

    Sampling is bounded and cached by the caller; it never adds a lateral
    connection or permits a maneuver over a solid line.
    """
    remaining = max(0, len(stage['lanes'])-completed)
    if not remaining or not hasattr(waypoint, 'next'):
        return None
    target = stage['lanes'][min(completed, len(stage['lanes'])-1)]
    side = 'Left' if target > waypoint.lane_id else 'Right'
    # Use topology's neighbor identity instead of assuming sign conventions.
    for name, getter in [('Left', waypoint.get_left_lane), ('Right', waypoint.get_right_lane)]:
        neighbor = getter()
        if neighbor is not None and (neighbor.lane_id-waypoint.lane_id)*(target-waypoint.lane_id)>0:
            side = name
            break
    distance = 0.0
    current = waypoint
    while distance < 150:
        if not int(current.lane_change) & int(getattr(api.LaneChange, side)):
            break
        nxt = [w for w in current.next(5) if w.road_id == waypoint.road_id and not w.is_junction]
        if len(nxt) != 1:
            break
        distance += 5
        current = nxt[0]
    budget_s = remaining*5.0+1.0
    # TM's last-lane-change reference is the change-over waypoint, not the
    # Python completion timestamp. At road speed its distance cooldown may
    # consume most of a short link between two consecutive changes.
    cooldown_distance = max(10.0, 10.0*speed_mps)
    return dict(moves=remaining, legal_distance_m=distance,
                budget_s=budget_s, recommended_mps=max(0, distance-8)/budget_s,
                tm_inter_change_distance_m=cooldown_distance,
                required_distance_estimate_m=remaining*20+(remaining-1)*cooldown_distance,
                urgent=distance < remaining*20+(remaining-1)*cooldown_distance+8)


def next_green(plan, signal_id, now):
    """Read-only prediction for fixed cross plans; no T clearance guesses."""
    for unit in plan['units']:
        if signal_id not in unit['signal_ids']:
            continue
        if unit['kind'] == 't':
            return None
        if signal_id in unit['always_green']:
            return dict(wait_s=0.0, green_s=None)
        initial = unit['initial_all_red_s']
        cycle = unit['nominal_cycle_s']
        age = (now-initial+unit['offset_s']) % cycle if now >= initial else 0
        starts = []
        offset = 0
        for stage in unit['stages']:
            if stage['states'][signal_id] == 'Green':
                starts.append((offset, stage['seconds']))
            offset += stage['seconds']
        for start, duration in starts:
            if now >= initial and start <= age < start+duration:
                return dict(wait_s=0.0, green_s=start+duration-age)
        wait, duration = min(((start-age) % cycle, duration) for start, duration in starts)
        if now < initial:
            wait += initial-now
        return dict(wait_s=wait, green_s=duration)


def gap_opportunity(window, ego_speed, front_to_stop, green, rear_speed, bumper_gap):
    """Conservative upstream courtesy budget; never grants a lane change.

    Work only while moving, with enough legal distance for the outstanding
    moves and TM cooldown. A downstream red queue must not be treated as
    available moving space. Prediction is heuristic, rechecked every frame.
    """
    if not window or ego_speed < 1 or rear_speed < 1 or green is None:
        return None
    reserve = window['required_distance_estimate_m']+8
    spare = window['legal_distance_m']-reserve
    if spare <= 0:
        return None
    horizon = min(6.0, spare/max(ego_speed, 1))
    if horizon < 1:
        return None
    if green['wait_s'] == 0 and green['green_s'] is not None and green['green_s'] < horizon+2:
        return None
    distance_to_stop = max(0, -front_to_stop)
    # Allow red upstream only if it will clear before arrival with a buffer.
    if green['wait_s'] > 0 and green['wait_s']+2 >= distance_to_stop/ego_speed:
        return None
    if distance_to_stop < reserve:
        return None
    desired_gap = 3+max(0, rear_speed-ego_speed)*2
    if bumper_gap >= desired_gap+2 or bumper_gap <= 0:
        return None
    # Ask the rear vehicle to lose distance gently. The limiter applies a
    # separate deceleration bound; no command accelerates ego or raises limits.
    target = max(0, ego_speed-(desired_gap+2-bumper_gap)/horizon)
    if target < 1:
        return None
    return dict(horizon_s=horizon, desired_gap_m=desired_gap+2, rear_target_mps=target)


def arrange_gaps(active, now, signals, api, log):
    """Publish deterministic, short upstream courtesy proposals before planning."""
    from .lane_change_coordinator import has_priority
    fixed_plan = getattr(signals, 'plan', None)
    if not fixed_plan:
        return
    winners = {}
    for record in active.values():
        if now < record.get('early_gap_check_after', -1):
            continue
        record['early_gap_check_after'] = now+.2
        record.pop('early_gap_plan', None)
        wp = record.get('frame_waypoint')
        proposal = record.get('lane_change_intent')
        pending = record.get('lane_change_request') or {}
        if (not proposal or not wp or wp.is_junction or record.get('frame_invalid') or
                pending.get('started') or record.get('sweep_occupancy')):
            continue
        if not has_priority(record, active, proposal, now)[0]:
            continue
        stage = record['progress'].stages[record['progress'].stage_index]
        velocity = observed(record, 'velocity');speed = math.hypot(velocity.x, velocity.y)
        window = lane_window(wp, stage, record['progress'].lane_obligations[record['progress'].stage_index], speed, api)
        target = (wp.road_id, proposal['target'])
        stop = signals.stops.get(target)
        if not stop:
            continue
        green = next_green(fixed_plan, stop['signal_id'], now)
        pos = observed(record, 'location');forward = wp.transform.get_forward_vector()
        front_to_stop = (pos.x-stop['x'])*stop['dx']+(pos.y-stop['y'])*stop['dy']+bounds(record).extent.x
        candidates = []
        for other in (active.neighbors(record, 40) if hasattr(active, 'neighbors') else active.values()):
            if other is record or other.get('last_lane') != target or not other['actor'].is_alive:
                continue
            at = observed(other, 'location')
            along = (at.x-pos.x)*forward.x+(at.y-pos.y)*forward.y
            if along < 0 and abs(at.z-pos.z)<2:
                candidates.append((abs(along), str(other['row']['vehicle_id']), other))
        if not candidates:
            continue
        distance, rear_id, rear = min(candidates, key=lambda x:(x[0],x[1]))
        rear_v = observed(rear, 'velocity');rear_speed=max(0,rear_v.x*forward.x+rear_v.y*forward.y)
        gap=distance-bounds(record).extent.x-bounds(rear).extent.x
        budget=gap_opportunity(window,speed,front_to_stop,green,rear_speed,gap)
        if budget is None:
            continue
        claim=dict(budget,road=wp.road_id,source=wp.lane_id,target=target[1],rear_id=rear_id,
                   expires_s=now+.25,legal_distance_m=window['legal_distance_m'],
                   tm_cooldown_m=window['tm_inter_change_distance_m'],target_green=green)
        key=(window['legal_distance_m'],str(record['row']['vehicle_id']))
        if rear_id not in winners or key < winners[rear_id][0]:
            winners[rear_id]=(key,record,claim)
    for _,record,claim in winners.values():
        record['early_gap_plan']=claim
        if now >= record.get('early_gap_log_after',-1):
            log.event(now,'early_gap_planned',vehicle_id=record['row']['vehicle_id'],**claim)
            record['early_gap_log_after']=now+2
