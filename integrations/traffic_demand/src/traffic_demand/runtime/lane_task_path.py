"""Short, legal adjacent-lane guidance for TM; no direct vehicle control."""
import math


CHANGE_LENGTH_M = 35
CHANGE_TAIL_M = 10


def adjacent_path(waypoint, target_lane, api, length_m=CHANGE_LENGTH_M,
                  tail_m=CHANGE_TAIL_M, min_width_m=None):
    """Build one smooth lateral transition and validate every crossed boundary.

    Reject insufficient road length, junctions, opposing lanes and forbidden
    markings. The path is a reference, not a collision-free trajectory: the
    caller must still gate the front/rear gap and protect swept occupancy.
    """
    side = None
    for name, getter in [('Left',waypoint.get_left_lane),('Right',waypoint.get_right_lane)]:
        neighbor=getter()
        if neighbor is not None and neighbor.lane_id==target_lane:side=name
    if side is None:return None
    points=[]
    for k in range(int(length_m+tail_m)+1):
        candidates=[waypoint] if k==0 else waypoint.next(float(k))
        same=[w for w in candidates if w.road_id==waypoint.road_id and w.lane_id==waypoint.lane_id and not w.is_junction]
        if len(same)!=1:return None
        source=same[0];other=source.get_left_lane() if side=='Left' else source.get_right_lane()
        if (other is None or other.lane_id!=target_lane or other.road_id!=source.road_id or
                other.lane_type!=api.LaneType.Driving or other.is_junction):return None
        if min_width_m is not None and min(source.lane_width, other.lane_width) < min_width_m:
            return None
        a,b=source.transform.get_forward_vector(),other.transform.get_forward_vector()
        if a.x*b.x+a.y*b.y+a.z*b.z<.99:return None
        if k<=length_m and not int(source.lane_change)&int(getattr(api.LaneChange,side)):return None
        t=min(1,k/length_m);blend=t*t*t*(10+t*(-15+6*t))
        x,y=source.transform.location,other.transform.location
        points.append(api.Location(x=x.x+(y.x-x.x)*blend,y=x.y+(y.y-x.y)*blend,z=x.z+(y.z-x.z)*blend))
    return points
