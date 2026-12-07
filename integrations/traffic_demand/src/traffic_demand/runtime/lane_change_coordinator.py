from .frame_state import observed
"""Deterministic, offline-testable arbitration for competing lane changes."""


def intent(record, road, source, target, now):
    """Return a short lived lane-change intent for one adjacent move."""
    previous = record.get('lane_change_intent') or {}
    same = (previous.get('road'), previous.get('source'), previous.get('target')) == (road, source, target)
    return dict(road=road, source=source, target=target, time=now,
                created_s=previous.get('created_s', previous.get('time', now)) if same else now,
                # CARLA's right direction is the positive lane-side move in
                # this runtime; the caller supplies the already resolved side.
                right=(target < source if source < 0 else target > source),
                vehicle_id=record.get('row', {}).get('vehicle_id'))


def competing(record, active, proposed, now, ttl=10.0):
    """Find an opposing reciprocal request in the same road segment."""
    for other in (active.neighbors(record, 40) if hasattr(active, 'neighbors') else active.values()):
        if other is record:
            continue
        if other.get('actor') is not None and not other['actor'].is_alive:
            continue
        if record.get('actor') is not None and other.get('actor') is not None:
            if observed(record, 'location').distance(observed(other, 'location')) > 40:
                continue
        request = other.get('lane_change_intent')
        if not request or now-request['time'] > ttl:
            continue
        if (request['road'] == proposed['road'] and
                ((request['source'] == proposed['target'] and request['target'] == proposed['source'])
                 or request['target'] == proposed['target'])):
            return other, request
    return None, None


def has_priority(record, active, proposed, now):
    """Right-side priority breaks reciprocal deadlocks deterministically.

    Ties use the stable vehicle id, so the result does not depend on dict
    iteration order. The loser must yield and never call force_lane_change.
    """
    # Compare against every contender, not the first dict entry. A live lease
    # wins over a new request; reciprocal right-side priority is retained.
    for other in (active.neighbors(record, 40) if hasattr(active, 'neighbors') else active.values()):
        found, request = competing(record, {id(other): other}, proposed, now)
        if found is None:
            continue
        if proposed.get('require_ready_contenders'):
            claim = other.get('lane_change_request') or {}
            if (claim.get('road') == request['road'] and claim.get('target') == request['target']
                    and (claim.get('started') or now - claim.get('time', -100) < 10)):
                return False, other
            ready = other.get('lane_change_ready') or (None, None, None, -100)
            if ready[:3] != (request['road'], request['source'], request['target']) or now - ready[3] > .45:
                continue
        # Experimental road-task ownership: one winner retains precedence
        # across its adjacent moves. Never overrides occupied-space checks.
        own_task=record.get('lane_task_rank')
        other_task=other.get('lane_task_rank')
        if own_task is not None and other_task is not None:
            def rank(item, task):
                state = item.get('lane_change_state')
                if state and state[-1] in ('source_lane_gap', 'target_lane_gap', 'rear_braking_risk',
                                           'path_unavailable', 'marking_or_neighbor_not_permitted'):
                    return (1, *task)
                return (0, *task)
            if rank(record, own_task) > rank(other, other_task):
                return False,other
            continue
        own = record.get('lane_change_request') or {}
        theirs = other.get('lane_change_request') or {}
        own_live = bool(own) and (own.get('started') or now-own.get('time', -100) < 10)
        other_live = bool(theirs) and (theirs.get('started') or now-theirs.get('time', -100) < 10)
        if own_live != other_live:
            if other_live:
                return False, other
            continue
        reciprocal = request['source'] == proposed['target'] and request['target'] == proposed['source']
        if reciprocal and proposed['right'] != request['right']:
            wins = bool(proposed['right'])
        else:
            wins = (proposed.get('created_s', proposed['time']), str(proposed.get('vehicle_id') or '')) < (
                request.get('created_s', request['time']), str(request.get('vehicle_id') or ''))
        if not wins:
            return False, other
    return True, None


def rear_braking_safe(rear_speed, ego_speed, bumper_gap, reaction_s=1.0,
                      comfortable_braking=3.0, minimum_gap=3.0):
    """MOBIL-inspired rear-vehicle safety envelope, not the full MOBIL model.

    Reserve reaction distance, then bound the deceleration needed to reduce
    the follower's speed to ego speed. Speeds are m/s and gaps are metres.
    Existing swept geometry and front-gap checks remain mandatory.
    """
    closing = max(0.0, rear_speed-ego_speed)
    available = bumper_gap-minimum_gap-closing*reaction_s
    if available <= 0:
        return closing == 0 and bumper_gap >= minimum_gap
    required = max(0.0, rear_speed*rear_speed-ego_speed*ego_speed)/(2*available)
    return required <= comfortable_braking

def rear_braking_metrics(rear_speed, ego_speed, gap):
    closing = max(0.0, rear_speed-ego_speed)
    reaction_distance = closing
    available = gap-3.0-reaction_distance
    energy = max(0.0, rear_speed**2-ego_speed**2)
    required = energy/(2*available) if available > 0 else None
    if gap < 3 or (closing > 0 and required is None):
        level = 'hard'
    elif (required or 0) <= 1.0:
        level = 'mild'
    elif required <= 3.0:
        level = 'moderate'
    else:
        level = 'hard'
    return dict(braking_level=level, required_deceleration_mps2=required,
                reaction_distance_m=reaction_distance,
                braking_distance_at_3_mps2_m=energy/6,
                required_gap_at_3_mps2_m=3+reaction_distance+energy/6)
