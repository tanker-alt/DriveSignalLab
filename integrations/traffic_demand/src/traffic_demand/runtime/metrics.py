"""Append-only run evidence with constant-sized aggregate state."""
import json
from collections import Counter
from pathlib import Path


class RunLog:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=False)
        self.files = {name: (self.folder/(name+'.jsonl')).open('w', encoding='utf-8', newline='\n')
                      for name in ('events', 'trips', 'metrics')}
        self.status = Counter()
        self.routes = {}
        self.terminal_due = 0
        self.spawned = 0
        self.resource_limited = False
        self.peak_active = self.peak_waiting = 0

    def write(self, name, row):
        self.files[name].write(json.dumps(row, sort_keys=True, allow_nan=False) + '\n')

    def event(self, now, kind, **fields):
        self.write('events', dict(sim_s=now, event=kind, **fields))

    def trip(self, row, status, now, detail=None, due=True, **fields):
        self.status[status] += 1
        self.terminal_due += int(due)
        counts = self.routes.setdefault(row['route_id'], Counter())
        counts[status] += 1
        actual = fields.pop('actual_depart_s', None)
        eligible = row.get('eligible_s')
        self.write('trips', dict(vehicle_id=row['vehicle_id'], route_id=row['route_id'],
                   entry_id=row['entry_id'], exit_id=row['exit_id'], planned_depart_s=row['depart_s'],
                   actual_depart_s=actual, exit_s=fields.pop('exit_s', now if status == 'completed' else None),
                   terminal_s=now, depart_delay_s=actual-row['depart_s'] if actual is not None else None,
                   quantization_delay_s=eligible-row['depart_s'] if eligible is not None else None,
                   insertion_wait_s=actual-eligible if actual is not None and eligible is not None else None,
                   completion_status=status, reason=detail, **fields))
        self.event(now, 'terminal', vehicle_id=row['vehicle_id'], status=status, reason=detail)

    def metric(self, now, queue, active, wall_s, tick_wall_s, network=None):
        self.peak_active = max(self.peak_active, active)
        self.peak_waiting = max(self.peak_waiting, queue.waiting)
        conserved = queue.due == queue.waiting + active + self.terminal_due
        waiting_by_entry = Counter()
        waiting_by_lane = {}
        for lane, rows in queue.queues.items():
            if rows:
                waiting_by_entry[rows[0]['entry_id']] += len(rows)
                waiting_by_lane['{}:{}'.format(*lane)] = len(rows)
        self.write('metrics', dict(sim_s=now, due=queue.due, waiting=queue.waiting,
                   active=active, terminal_due=self.terminal_due, conservation_ok=conserved,
                   waiting_by_entry=dict(waiting_by_entry), waiting_by_lane=waiting_by_lane,
                   network=network,
                   wall_s=wall_s, rtf=now/wall_s if wall_s else 0, tick_wall_s=tick_wall_s))
        for handle in self.files.values():
            handle.flush()
        if not conserved:
            raise RuntimeError('vehicle conservation violated')

    def close(self):
        for handle in self.files.values():
            handle.close()
