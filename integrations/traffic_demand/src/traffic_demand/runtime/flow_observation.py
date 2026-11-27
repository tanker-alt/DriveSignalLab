"""Sample approach queues and retain a common-window clearance checkpoint."""
import json
import math
import xml.etree.ElementTree as ET
from collections import defaultdict

from .frame_state import bounds, observed
from .traffic_efficiency import TrafficEfficiency


class FlowObservation:
    def __init__(self, signals, road_map, plan, design, log, interval, checkpoint_s=None):
        self.interval = interval
        self.checkpoint_s = checkpoint_s
        self.log = log
        self.signals = signals
        self.index = 0
        self.lanes = {}
        self.detection = {}
        self.efficiency = None
        self.boundary = None
        if design.get('config', {}).get('type') == 'heterogeneous':
            connected = {seam[side] for seam in design['seams'] for side in ('road_a', 'road_b')}
            self.boundary = {road for j in design['junctions'] for road in j['arms'].values()} - connected
        if plan is not None:
            units = {sid: u['unit_id'] for u in plan['units'] for sid in u['signal_ids']}
            lengths = {int(road.attrib['id']): float(road.attrib['length'])
                       for road in ET.fromstring(road_map.to_opendrive()).findall('road')}
            for key, stop in signals.stops.items():
                approach = '{}:{}'.format(*key)
                self.lanes[key] = (approach, units[stop['signal_id']])
                self.detection[key] = max(1., stop['s'] if key[1] < 0 else lengths[key[0]] - stop['s'])
            self.efficiency = TrafficEfficiency(
                approach_ids=[value[0] for value in self.lanes.values()], window_seconds=60)

    def sample(self, now, active, pending):
        if self.checkpoint_s is not None and now >= self.checkpoint_s:
            rows = [dict(vehicle_id=r['row']['vehicle_id'], lane=r.get('last_lane'),
                         stopped_s=r.get('continuous_stopped_s', 0),
                         speed_mps=r.get('last_speed_mps'),
                         red=bool(r.get('red_violation')),
                         merge_timeout=bool(r.get('timeout_reported')))
                    for r in active.values()]
            waiting = [r['vehicle_id'] for group in pending.queues.values() for r in group]
            document = dict(sim_s=now, active=rows, waiting=waiting)
            (self.log.folder / 'drain_checkpoint.json').write_text(json.dumps(document) + '\n')
            self.checkpoint_s = None
        if self.efficiency is None:
            return
        members = defaultdict(list)
        for record in active.values():
            key = record.get('last_lane')
            stop = record.get('signal_wait')
            if key not in self.lanes or stop is None:
                continue
            signed = stop['front_to_stop_m']
            if signed > 0:
                continue
            line = self.signals.stops[key]
            vertices = bounds(record).get_world_vertices(observed(record, 'transform'))
            rear = max((line['x']-v.x)*line['dx'] + (line['y']-v.y)*line['dy'] for v in vertices)
            members[key].append((-signed, rear, record['last_speed_mps']))
        rows = []
        for key, (approach, junction) in self.lanes.items():
            group = []
            for front, rear, speed in sorted(members[key]):
                if speed > 1.0 or (not group and front > 10.0) or (group and front-group[-1][1] > 5.0):
                    break
                group.append((front, rear))
            head = group[0][0] if group else None
            length = max(0., min(self.detection[key], group[-1][1]) - head) if group else 0.
            rows.append(dict(approach_id=approach, junction_id=junction, metric_status='valid',
                             queue_vehicle_count=len(group), queue_head_distance_m=head,
                             queue_length_m=length, detection_length_m=self.detection[key]))
        self.efficiency.update(self.index, now, [], rows)
        self.index += 1

    def publish(self):
        if self.efficiency is None:
            return
        paired = []
        with (self.log.folder / 'trips.jsonl').open() as source:
            for line in source:
                trip = json.loads(line)
                departure, exit_time = trip['actual_depart_s'], trip['exit_s']
                duration = exit_time - departure if departure is not None and exit_time is not None else None
                ok = duration is not None and math.isfinite(duration) and duration >= 0
                if self.boundary is not None:
                    ok = ok and (trip.get('exit_plane_point') or {}).get('road_id') in self.boundary
                paired.append(dict(status='paired' if ok else 'censored', travel_time_s=duration,
                                   reason=trip['completion_status']))
        result = self.efficiency.summary(paired)
        result['travel_time']['definition'] = 'actual insertion to observed network boundary, completed pairs only'
        result['queue'].update(sample_interval_s=self.interval,
                               observation_geometry='signed vehicle distances projected on designed stop plane')
        del result['throughput']
        (self.log.folder / 'flow_observation.json').write_text(json.dumps(result, indent=2) + '\n')
