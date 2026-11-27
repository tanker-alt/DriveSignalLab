"""Conservative sampled, directed lane-change windows; no server connection."""
import math
import carla


def windows(graph, step_m=1.0, minimum_m=35.0):
    if not math.isfinite(step_m) or step_m <= 0 or minimum_m <= 0:
        raise ValueError('positive sampling step and minimum length required')
    result = []
    for key, (start, end) in sorted(graph.segments.items()):
        direction = 1 if end.s > start.s else -1
        length = abs(end.s-start.s)
        for side in ('Left', 'Right'):
            run = []
            def flush():
                if len(run) > 1:
                    span = abs(run[-1][0]-run[0][0])
                    result.append(dict(road_id=key[0], section_id=key[1],
                        from_lane=key[2], to_lane=run[0][1], side=side,
                        start_s=run[0][0], end_s=run[-1][0], length_m=span,
                        minimum_m=minimum_m, usable=span >= minimum_m))
                run.clear()
            for i in range(math.ceil(length/step_m)+1):
                s = start.s + direction*min(i*step_m, length)
                a = graph.map.get_waypoint_xodr(key[0], key[2], s)
                b = (a.get_left_lane() if side == 'Left' else a.get_right_lane()) if a else None
                legal = (a and b and not a.is_junction and not b.is_junction
                         and b.lane_type == carla.LaneType.Driving
                         and b.road_id == a.road_id and b.section_id == a.section_id
                         and int(a.lane_change) & int(getattr(carla.LaneChange, side)))
                if legal:
                    f, g = a.transform.get_forward_vector(), b.transform.get_forward_vector()
                    legal = f.x*g.x+f.y*g.y+f.z*g.z > .99
                if not legal:
                    flush()
                else:
                    if run and run[-1][1] != b.lane_id:
                        flush()
                    run.append((s, b.lane_id))
            flush()
    return dict(sample_step_m=step_m, minimum_change_m=minimum_m,
                validation='sampled topology and marking permissions; not dynamic validation',
                windows=result)
