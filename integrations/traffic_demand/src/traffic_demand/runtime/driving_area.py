"""Map-based road membership and marking checks, independent of frozen XYZ."""
import math


def driving_sample(road_map, location, previous, carla):
    waypoint = road_map.get_waypoint(location, project_to_road=True, lane_type=carla.LaneType.Driving)
    if waypoint is None:
        return None, False, True
    center = waypoint.transform.location
    # CARLA projects to lane center; do not accept arbitrary off-road projection.
    on_road = (math.hypot(location.x-center.x, location.y-center.y) <= waypoint.lane_width/2 + .15
               and abs(location.z-center.z) <= 1.5)
    allowed = True
    if (on_road and previous is not None and not previous.is_junction and not waypoint.is_junction
            and previous.road_id == waypoint.road_id and previous.lane_id != waypoint.lane_id):
        source = road_map.get_waypoint_xodr(previous.road_id, previous.lane_id, waypoint.s)
        allowed = False
        if source is not None:
            for side in ('Left', 'Right'):
                neighbor = source.get_left_lane() if side == 'Left' else source.get_right_lane()
                if neighbor is None:
                    continue
                a, b = source.transform.get_forward_vector(), neighbor.transform.get_forward_vector()
                if (neighbor.road_id == waypoint.road_id and neighbor.lane_id == waypoint.lane_id
                        and neighbor.lane_type == carla.LaneType.Driving and a.x*b.x+a.y*b.y+a.z*b.z > .99
                        and int(source.lane_change) & int(getattr(carla.LaneChange, side))):
                    allowed = True
    return waypoint, on_road, allowed
