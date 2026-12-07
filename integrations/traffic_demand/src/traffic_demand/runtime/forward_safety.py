"""Local longitudinal safety checks shared by TM and the manual controllers."""
import math

from .frame_state import bounds, observed


def longitudinal_speed(record):
    transform = observed(record, 'transform')
    velocity = observed(record, 'velocity')
    forward = transform.get_forward_vector()
    return velocity.x * forward.x + velocity.y * forward.y


def forward_limit(record, frame, admission=None):
    """Return the lowest local speed cap and its supporting actor and gap."""
    if not record.get('last_lane'):
        return None
    position = observed(record, 'location')
    forward = observed(record, 'transform').get_forward_vector()
    ego = max(0., longitudinal_speed(record))
    own = bounds(record).extent
    radius = own.x + frame.max_length + max(7., ego * .8 + ego**2 / 5.)
    best = None
    for other in frame.neighbors(record, radius):
        if other is record or 'crossed_tick' in other:
            continue
        here = observed(other, 'location')
        if abs(here.z - position.z) > 2.:
            continue
        x, y = here.x - position.x, here.y - position.y
        along = x * forward.x + y * forward.y
        if along <= 0:
            continue
        heading = observed(other, 'transform').get_forward_vector()
        dot = heading.x * forward.x + heading.y * forward.y
        if dot < .75:
            continue
        box = bounds(other).extent
        cross = abs(heading.x * forward.y - heading.y * forward.x)
        lateral = abs(x * forward.y - y * forward.x)
        if lateral > own.y + box.y * dot + box.x * cross + .15:
            continue
        gap = along - own.x - box.x * dot - box.y * cross
        velocity = observed(other, 'velocity')
        lead = velocity.x * forward.x + velocity.y * forward.y
        # Include actuation delay and usable stopping room, even at a lane seam.
        remaining = max(0., gap - 1.25 - max(0., -lead) * .5)
        cap = (math.sqrt(1.5**2 + max(0., lead)**2 + 5. * remaining) - 1.5) * 3.6
        hard = ego > .25 and gap < 1.0 + max(0., ego - lead) * .3 + max(0., ego**2 - max(0., lead)**2) / 11.
        result = (max(0., cap), other['row']['vehicle_id'], gap, hard)
        if not hard and admission is not None and admission.independent_paths(record, other):
            continue
        if best is None or (not hard, result[0]) < (not best[3], best[0]):
            best = result
    return best


def safely_aligned(record):
    waypoint = record.get('frame_waypoint')
    if waypoint is None or waypoint.is_junction:
        return False
    transform = observed(record, 'transform')
    reference = waypoint.transform
    yaw = abs((transform.rotation.yaw - reference.rotation.yaw + 180) % 360 - 180)
    if yaw > 8:
        return False
    tangent = reference.get_forward_vector()
    delta = transform.location - reference.location
    lateral = abs(delta.x * tangent.y - delta.y * tangent.x)
    box = bounds(record).extent
    return lateral + box.y + box.x * math.sin(math.radians(yaw)) < waypoint.lane_width / 2
