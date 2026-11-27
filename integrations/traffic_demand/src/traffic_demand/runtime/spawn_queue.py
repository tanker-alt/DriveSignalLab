"""Streaming due cursor and fixed-route-lane FIFO queues."""
from collections import deque
import math


def executable_time(planned, dt):
    tick = math.ceil(planned / dt)
    while tick * dt < planned:
        tick += 1
    return tick * dt


class SpawnQueue:
    def __init__(self, rows, routes, dt):
        self.rows = iter(rows)
        self.next = next(self.rows, None)
        self.routes, self.dt = routes, dt
        self.queues = {}
        self.due = 0
        self.waiting = 0

    def advance(self, now):
        while self.next is not None and self.next['depart_s'] <= now:
            row = dict(self.next)
            route = self.routes[row['route_id']]
            lane = (route['origin'], route['lane'])
            row['eligible_s'] = executable_time(row['depart_s'], self.dt)
            row['wait_reason'] = None
            self.queues.setdefault(lane, deque()).append(row)
            self.due += 1
            self.waiting += 1
            self.next = next(self.rows, None)

    def heads(self):
        # Oldest eligible head first, avoiding permanent lane starvation at capacity.
        return sorted(((lane, q[0]) for lane, q in self.queues.items() if q),
                      key=lambda item: (item[1]['depart_s'], item[1]['vehicle_id']))

    def pop(self, lane):
        row = self.queues[lane].popleft()
        self.waiting -= 1
        if not self.queues[lane]:
            del self.queues[lane]
        return row

    def remaining_future(self):
        if self.next is not None:
            yield self.next
        yield from self.rows
