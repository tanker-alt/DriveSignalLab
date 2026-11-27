"""Look ahead to the next ring stop before a connector hands off to its approach."""
import math


class RingSignalPreview:
    def __init__(self, signals):
        self.stops = signals.stops
        self.units = {}
        for unit in (getattr(signals, 'plan', None) or {}).get('units', []):
            if unit['kind'] == 'roundabout':
                self.units.update((sid, unit) for sid in unit['signal_ids'])

    def phase(self, unit, sid, now):
        initial = unit['initial_all_red_s']
        if now < initial:
            return 'Red', 0.
        age = (now - initial + unit['offset_s']) % unit['nominal_cycle_s']
        stages = unit['stages']
        for index, stage in enumerate(stages):
            if age < stage['seconds']:
                break
            age -= stage['seconds']
        color = stage['states'][sid]
        if color == 'Red':
            return color, 0.
        remaining = stage['seconds'] - age
        for step in range(1, len(stages)):
            stage = stages[(index + step) % len(stages)]
            if stage['states'][sid] == 'Red':
                break
            remaining += stage['seconds']
        return color, remaining

    def next_line(self, points, source_length):
        remaining = 0.
        for before, after in zip(points, points[1:]):
            chord = math.hypot(after['x'] - before['x'], after['y'] - before['y'])
            key = (after['road_id'], after['lane_id'])
            stop = self.stops.get(key)
            if stop and stop['signal_id'] in self.units:
                station = stop['s']
                if before['road_id'] == after['road_id'] and before['lane_id'] == after['lane_id']:
                    span = after['s'] - before['s']
                    if span and 0 <= (station - before['s']) / span <= 1:
                        t = (station - before['s']) / span
                        return stop['signal_id'], remaining + t * chord - source_length
            remaining += chord
            if remaining > 30:
                break
        return None

    def speed_cap(self, points, now, speed_mps, front_offset, local_stop):
        if len(points) < 2:
            return math.inf
        # Prioritize the local stop line when the body has reached its approach.
        if local_stop and local_stop['signal_id'] in self.units and local_stop['front_to_stop_m'] <= 0:
            sid, distance = local_stop['signal_id'], -local_stop['front_to_stop_m']
        else:
            result = self.next_line(points, front_offset)
            if result is None:
                return math.inf
            sid, distance = result
        color, to_red = self.phase(self.units[sid], sid, now)
        if distance < .2:
            return math.inf
        if color != 'Red' and distance / max(speed_mps, 2.) + .4 <= to_red:
            return math.inf
        # If yellow was reached too late for this braking profile, the local
        # yellow decision remains responsible for stopping or proceeding.
        if color == 'Yellow' and distance < speed_mps**2 / 8.4 + speed_mps*.1 + .8:
            return math.inf
        return math.sqrt(max(0., 4 * (distance - .8)))
