"""Yield conflicting circular movements while preserving the signal plan."""
from collections import defaultdict


class RingRightOfWay:
    def __init__(self, design):
        self.approaches = {}
        self.committed = {}
        self.holding = {}
        for ring in design.get('roundabouts', []):
            ring_roads = set(ring['ring_roads'])
            for road in ring_roads:
                connections = [c for c in ring['connections'] if c['source'] == road]
                circular_lanes = sorted({abs(c['source_lane']) for c in connections
                                         if c['target'] in ring_roads})
                if len(circular_lanes) != 2:
                    continue
                inner, outer = circular_lanes
                for c in connections:
                    lane = c['source_lane']
                    if abs(lane) == inner and c['target'] not in ring_roads:
                        self.approaches[(road, lane)] = (road, 'exiting', c)
                    elif abs(lane) == outer and c['target'] in ring_roads:
                        self.approaches[(road, lane)] = (road, 'circulating', c)

    def approach(self, record):
        stop = record.get('signal_wait')
        movement = self.approaches.get(record.get('last_lane'))
        if stop is None or movement is None or stop['front_to_stop_m'] < -22:
            return None
        _, _, connection = movement
        progress = record['progress']
        index = progress.stage_index + 1
        if index <= 0 or index >= len(progress.stages):
            return None
        stage = progress.stages[index]
        point = progress.points[stage['first']]
        if (point['road_id'], point['lane_id']) != (connection['road'], connection['lane']):
            return None
        return movement

    def in_conflict_area(self, record, movement):
        _, _, connection = movement
        waypoint = record.get('frame_waypoint')
        if waypoint is None:
            return True
        if waypoint.road_id in (connection['source'], connection['road']):
            return True
        # The cached projection can switch between neighboring connectors.
        if waypoint.is_junction:
            return True
        if waypoint.road_id != connection['target']:
            return False
        progress = record['progress']
        if progress.stage_index < 0:
            return True
        stage = progress.stages[progress.stage_index]
        if stage['key'] != ('road', waypoint.road_id):
            return False
        return abs(waypoint.s - progress.points[stage['first']]['s']) < 5

    def update(self, active, now, log):
        self.committed = {aid: movement for aid, movement in self.committed.items()
                          if aid in active and self.in_conflict_area(active[aid], movement)}
        by_road = defaultdict(lambda: defaultdict(list))
        approaches = {}
        for aid, movement in self.committed.items():
            road, kind, _ = movement
            by_road[road][kind + '_occupied'].append(aid)
        for aid, record in active.items():
            if aid in self.committed or 'crossed_tick' in record:
                continue
            movement = self.approach(record)
            if movement is None:
                continue
            approaches[aid] = movement
            road, kind, _ = movement
            stop = record['signal_wait']
            if stop['front_to_stop_m'] >= 0 or (stop['front_to_stop_m'] >= -.25 and stop['state'] != 'Red'):
                self.committed[aid] = movement
                by_road[road][kind + '_occupied'].append(aid)
            elif kind == 'circulating' and stop['state'] != 'Red':
                by_road[road]['circulating_approach'].append(aid)

        holding = {}
        for aid, (road, kind, connection) in approaches.items():
            if aid in self.committed:
                continue
            nearby = by_road[road]
            blockers = (nearby['exiting_occupied'] if kind == 'circulating' else
                        nearby['circulating_occupied'] + nearby['circulating_approach'])
            if blockers:
                holding[aid] = blockers[0]
                if aid not in self.holding:
                    log.event(now, 'roundabout_conflict_yield',
                              vehicle_id=active[aid]['row']['vehicle_id'],
                              blocker_vehicle_id=active[blockers[0]]['row']['vehicle_id'],
                              road_id=road, connector=connection['road'], movement=kind)
        for aid in self.holding.keys() - holding.keys():
            if aid in active:
                log.event(now, 'roundabout_conflict_release', vehicle_id=active[aid]['row']['vehicle_id'])
        self.holding = holding
