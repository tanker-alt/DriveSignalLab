"""Small, deterministic coordination layer used above CARLA Traffic Manager.

The module deliberately has no CARLA dependency.  It is suitable for offline
tests and can be fed observations collected by the runner.
"""
from collections import defaultdict

STATES = ('requested', 'reserved', 'committed', 'executing', 'completed', 'aborted')
MODES = ('tm_only', 'tm_with_safety', 'tm_with_recovery')


class Reservation(object):
    def __init__(self, vehicle_id, road, source, target, now, longitudinal=None,
                 duration_s=10.0, junction_id=None, movement=None):
        self.vehicle_id = vehicle_id
        self.road, self.source, self.target = road, source, target
        self.created_s = now
        self.updated_s = now
        self.expires_s = now + max(0.1, float(duration_s))
        self.longitudinal = longitudinal or (None, None)
        self.junction_id, self.movement = junction_id, movement
        self.state = 'requested'
        self.reason = None

    def transition(self, state, now, reason=None):
        allowed = {'requested': ('reserved', 'aborted'), 'reserved': ('committed', 'aborted'),
                   'committed': ('executing', 'aborted'), 'executing': ('completed', 'aborted'),
                   'completed': (), 'aborted': ()}
        if state not in allowed[self.state]:
            raise ValueError('invalid reservation transition {} -> {}'.format(self.state, state))
        self.state, self.updated_s, self.reason = state, now, reason
        return self

    def expired(self, now):
        return now >= self.expires_s and self.state not in ('completed', 'aborted')

    def as_dict(self):
        return dict(vehicle_id=self.vehicle_id, road=self.road, source=self.source,
                    target=self.target, state=self.state, created_s=self.created_s,
                    updated_s=self.updated_s, expires_s=self.expires_s,
                    longitudinal=self.longitudinal, junction_id=self.junction_id,
                    movement=self.movement, reason=self.reason)


class MovementGate(object):
    """Movement-level entry gate: allow, slow, or deny."""
    def __init__(self, conflicts=None, queue_limit=8, occupancy_limit=1):
        self.conflicts = {k: set(v) for k, v in (conflicts or {}).items()}
        self.queue_limit, self.occupancy_limit = queue_limit, occupancy_limit

    def decide(self, movement, signal='Green', queue=0, occupied=0, downstream_clear=True,
               conflict_active=None):
        if signal in ('Red', 'Unknown'):
            return 'deny'
        if occupied >= self.occupancy_limit or not downstream_clear:
            return 'slow'
        active = set(conflict_active or ())
        if active.intersection(self.conflicts.get(movement, set())):
            return 'deny'
        if queue >= self.queue_limit:
            return 'slow'
        return 'allow'


class DeadlockMonitor(object):
    def __init__(self, low_speed_mps=0.5, low_speed_s=30.0, junction_timeout_s=90.0):
        self.low_speed_mps, self.low_speed_s = low_speed_mps, low_speed_s
        self.junction_timeout_s = junction_timeout_s
        self._low_since, self._junction_since = {}, {}
        self.recoveries = 0
        self._stalled = set()

    def observe(self, now, vehicles, junction_vehicles=None):
        junction_vehicles = junction_vehicles or {}
        stalled, timed_out = [], []
        self._low_since = {vid: t for vid, t in self._low_since.items() if vid in vehicles}
        self._junction_since = {jid: t for jid, t in self._junction_since.items() if jid in junction_vehicles}
        for vid, row in vehicles.items():
            speed = row.get('speed_mps', 0.0)
            if speed < self.low_speed_mps:
                self._low_since.setdefault(vid, now)
                if now - self._low_since[vid] >= self.low_speed_s:
                    stalled.append(vid)
            else:
                self._low_since.pop(vid, None)
        for jid, rows in junction_vehicles.items():
            if rows:
                self._junction_since.setdefault(jid, now)
                if now - self._junction_since[jid] >= self.junction_timeout_s:
                    timed_out.append(jid)
            else:
                self._junction_since.pop(jid, None)
        deadlocked = bool(stalled or timed_out)
        new_stalled = sorted(set(stalled)-self._stalled)
        self._stalled = set(stalled)
        return dict(deadlocked=deadlocked, stalled=stalled, new_stalled=new_stalled,
                    timed_out_junctions=timed_out, action='observe' if deadlocked else 'none')


class Coordinator(object):
    def __init__(self, mode='tm_only', gate=None, monitor=None):
        if mode not in MODES:
            raise ValueError('unsupported coordination mode: '+str(mode))
        self.mode, self.gate = mode, gate or MovementGate()
        self.monitor = monitor or DeadlockMonitor()
        self.reservations = {}
        self.stats = defaultdict(int)

    def request_lane_change(self, vehicle_id, road, source, target, now, **kwargs):
        old = self.reservations.get(vehicle_id)
        if old and old.state not in ('completed', 'aborted'):
            return old
        r = Reservation(vehicle_id, road, source, target, now, **kwargs)
        self.reservations[vehicle_id] = r
        self.stats['requested'] += 1
        if self.mode == 'tm_only':
            r.transition('reserved', now, 'tm_only')
            r.transition('committed', now, 'tm_only')
        return r

    def advance(self, vehicle_id, now, observed_lane=None, target_lane=None, permitted=True):
        r = self.reservations.get(vehicle_id)
        if r is None or r.state in ('completed', 'aborted'):
            return r
        if r.expired(now):
            r.transition('aborted', now, 'expired'); self.stats['aborted'] += 1; return r
        if not permitted and r.state in ('requested', 'reserved'):
            r.transition('aborted', now, 'not_permitted'); self.stats['failed'] += 1; return r
        if r.state == 'requested': r.transition('reserved', now)
        if r.state == 'reserved': r.transition('committed', now)
        if r.state == 'committed': r.transition('executing', now)
        if r.state == 'executing' and observed_lane == (target_lane if target_lane is not None else r.target):
            r.transition('completed', now); self.stats['completed'] += 1
        return r

    def gate_entry(self, *args, **kwargs):
        if self.mode == 'tm_only': return 'allow'
        return self.gate.decide(*args, **kwargs)

    def observe(self, now, vehicles, junction_vehicles=None):
        if self.mode != 'tm_with_recovery': return dict(deadlocked=False, action='none')
        result = self.monitor.observe(now, vehicles, junction_vehicles)
        self.stats['stagnation_events'] += len(result.get('new_stalled', []))
        return result
