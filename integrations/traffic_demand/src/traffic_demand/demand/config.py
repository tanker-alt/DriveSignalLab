"""Strict v1 offline demand contract (no CARLA dependency)."""
import hashlib
import json
import math
from pathlib import Path

SCHEMA = 'traffic_demand.config.1'
VERSION = '1.0.0'
PRESETS = {'low': 0.5, 'normal': 1.0, 'high': 1.3, 'overload': 1.6}


def encoded(value):
    return (json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2,
                       allow_nan=False) + '\n').encode('utf-8')


def digest(value):
    return hashlib.sha256(encoded(value)).hexdigest()


def read_config(path):
    def pairs(items):
        result = {}
        for key, value in items:
            if key in result:
                raise ValueError('duplicate JSON key: ' + key)
            result[key] = value
        return result
    return json.loads(Path(path).read_text(encoding='utf-8-sig'), object_pairs_hook=pairs)


def number(value, name, positive=False):
    try:
        finite = math.isfinite(value) if isinstance(value, (int, float)) else False
    except OverflowError:
        finite = False
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not finite or value < 0 or (positive and value == 0)):
        raise ValueError(name + ' must be a finite ' + ('positive' if positive else 'nonnegative') + ' number')
    return value


def finite_sum(values, name):
    try:
        return number(math.fsum(values), name)
    except OverflowError:
        raise ValueError(name + ' exceeds finite numeric range')


def boundary_id(road, lane, prefix='entry'):
    return '{}_road_{}_{}'.format(prefix, road, 'neg' if lane < 0 else 'pos')


def catalogs(adapter):
    """Group boundary lanes by road and OpenDRIVE lane direction."""
    entries = {}
    for lane in adapter['entries']:
        eid = boundary_id(lane['road_id'], lane['lane_id'])
        entry = entries.setdefault(eid, dict(entry_id=eid, display_name=eid,
                                            road_id=lane['road_id'], lane_ids=[], route_ids=[]))
        entry['lane_ids'].append(lane['lane_id'])
    routes = []
    for original in sorted(adapter['route_catalog'], key=lambda r: r['route_id']):
        row = dict(original)
        row['entry_id'] = boundary_id(row['origin'], row['lane'])
        row['exit_id'] = boundary_id(row['destination'], row['destination_lane'], 'exit')
        entries[row['entry_id']]['route_ids'].append(row['route_id'])
        routes.append(row)
    for entry in entries.values():
        entry['lane_ids'] = sorted(set(entry['lane_ids']))
    return ([entries[k] for k in sorted(entries)], routes)


def template(map_id, map_hash, entries, routes):
    return dict(schema_version=SCHEMA, map_id=map_id, map_sha256=map_hash,
                route_catalog_sha256=digest(routes), seed=42, begin_s=0, duration_s=3600,
                profile='normal', demand_scale=1.0, arrival_model='poisson',
                entry_rates_vph={e['entry_id']: 360 for e in entries},
                od_profile='balanced', depart_lane_policy='fixed_from_route', vehicle_type='passenger')


def resolve(config, map_id, map_hash, entries, routes):
    required = set(template(map_id, map_hash, entries, routes)) - {'route_mode'}
    if not isinstance(config, dict):
        raise ValueError('config must be an object')
    optional = {'route_weights', 'time_profile', 'route_mode', 'route_bundle'}
    if required - set(config) or set(config) - required - optional:
        raise ValueError('missing/unknown config fields: {} / {}'.format(
            sorted(required - set(config)), sorted(set(config) - required - optional)))
    for key, expected in [('schema_version', SCHEMA), ('map_id', map_id),
                          ('map_sha256', map_hash), ('route_catalog_sha256', digest(routes)),
                          ('depart_lane_policy', 'fixed_from_route'), ('vehicle_type', 'passenger')]:
        if config[key] != expected:
            raise ValueError(key + ' mismatch or unsupported value')
    if type(config['seed']) is not int:
        raise ValueError('seed must be an integer')
    # route_mode is explicit so future generated-route strategies can coexist
    # with the frozen catalog route semantics. Omitted by legacy configs.
    route_mode = config.get('route_mode', 'catalog')
    if route_mode not in ('catalog', 'random_turns'):
        raise ValueError('unsupported route_mode: ' + str(route_mode))
    if route_mode == 'random_turns' and not config.get('route_bundle'):
        raise ValueError('random_turns requires route_bundle')
    for key, choices in [('profile', PRESETS), ('arrival_model', ('deterministic', 'poisson')),
                         ('od_profile', ('balanced', 'weighted'))]:
        if not isinstance(config[key], str) or config[key] not in choices:
            raise ValueError('unsupported ' + key)
    begin = number(config['begin_s'], 'begin_s')
    duration = number(config['duration_s'], 'duration_s', positive=True)
    end = number(begin + duration, 'end_s', positive=True)
    if end <= begin:
        raise ValueError('duration_s is below time precision')
    scale = number(config['demand_scale'], 'demand_scale') * PRESETS[config['profile']]
    number(scale, 'resolved scale')
    rates = config['entry_rates_vph']
    if not isinstance(rates, dict) or set(rates) != {e['entry_id'] for e in entries}:
        raise ValueError('entry_rates_vph must contain every entry exactly (use 0 to disable)')
    weights = config.get('route_weights', {})
    if not isinstance(weights, dict) or set(weights) - {r['route_id'] for r in routes}:
        raise ValueError('route_weights contains unknown routes or is not an object')
    if config['od_profile'] == 'balanced' and 'route_weights' in config:
        raise ValueError('route_weights is only valid for weighted OD')
    if config['od_profile'] == 'weighted' and 'route_weights' not in config:
        raise ValueError('weighted OD requires route_weights; omitted routes have zero weight')
    for key, value in weights.items():
        number(value, 'route weight ' + key)
    segments = config.get('time_profile', [dict(begin_s=begin, end_s=end, multiplier=1.0)])
    if not isinstance(segments, list) or not segments:
        raise ValueError('time_profile must be a nonempty list')
    cursor = begin
    for seg in segments:
        if not isinstance(seg, dict) or set(seg) != {'begin_s', 'end_s', 'multiplier'}:
            raise ValueError('time_profile segment requires begin_s/end_s/multiplier')
        a = number(seg['begin_s'], 'segment begin_s')
        b = number(seg['end_s'], 'segment end_s')
        number(seg['multiplier'], 'segment multiplier')
        if a != cursor or b <= a or b > end:
            raise ValueError('time_profile must be contiguous, ordered and cover the demand interval')
        cursor = b
    if cursor != end:
        raise ValueError('time_profile does not cover the demand interval')
    probabilities, effective, expected = {}, {}, {}
    for entry in entries:
        eid, ids = entry['entry_id'], entry['route_ids']
        base = number(rates[eid], 'rate ' + eid)
        if base > 0 and not ids:
            raise ValueError('positive entry has no legal route: ' + eid)
        local = [1.0 if config['od_profile'] == 'balanced' else weights.get(r, 0) for r in ids]
        # Scale first to avoid overflow when normalizing large finite weights.
        largest = max(local) if local else 0
        if not largest and (ids or base > 0):
            raise ValueError('route weight sum is zero: ' + eid)
        normalized = [w / largest for w in local] if largest else []
        total = math.fsum(normalized)
        probabilities[eid] = {rid: w / total for rid, w in zip(ids, normalized)}
        effective[eid] = number(base * scale, 'effective rate ' + eid)
        expected[eid] = finite_sum((number(effective[eid] / 3600 * s['multiplier'] *
                              (s['end_s'] - s['begin_s']), 'segment intensity') for s in segments),
                              'expected count')
    finite_sum(expected.values(), 'total expected count')
    result = dict(config)
    result.update(preset_version='traffic_demand.presets.1', profile_multiplier=PRESETS[config['profile']],
                  resolved_multiplier=scale, time_profile=segments, route_probabilities=probabilities,
                  effective_entry_rates_vph=effective, expected_by_entry=expected)
    return result
