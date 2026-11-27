"""Reproducible intensity sampling and bounded-memory scenario export."""
import hashlib
import heapq
import json
import math
import random
import tempfile
from collections import Counter
from pathlib import Path
from traffic_demand.maps import MAP_IDS
from .config import VERSION, catalogs, digest, encoded, resolve, template

RNG_RULE = 'sha256(JSON compact [seed,entry_id,stream]) big-endian integer; Python MT19937 random(); arrival=-log1p(-U); route=inverse-CDF'


def rng(seed, entry_id, stream):
    payload = json.dumps([seed, entry_id, stream], separators=(',', ':'), ensure_ascii=True).encode('ascii')
    return random.Random(int.from_bytes(hashlib.sha256(payload).digest(), 'big'))


def arrivals(config, eid):
    source = rng(config['seed'], eid, 'arrival')
    poisson = config['arrival_model'] == 'poisson'
    def step():
        # random() can return zero: a zero interval is valid for inverse CDF.
        return -math.log1p(-source.random()) if poisson else 1.0
    threshold = step() if poisson else 0.5
    cumulative = 0.0
    for segment in config['time_profile']:
        rate = config['effective_entry_rates_vph'][eid] / 3600 * segment['multiplier']
        mass = rate * (segment['end_s'] - segment['begin_s'])
        limit = cumulative + mass
        if rate > 0:
            while threshold < limit:
                depart = segment['begin_s'] + (threshold - cumulative) / rate
                # Preserve half-open semantics under floating point rounding.
                if depart < segment['end_s']:
                    yield depart
                next_threshold = threshold + step()
                if next_threshold <= threshold:
                    raise ValueError('arrival intensity exceeds floating point precision')
                threshold = next_threshold
        cumulative = limit


def entry_rows(config, eid, route_by_id):
    chooser = rng(config['seed'], eid, 'route')
    choices = sorted(config['route_probabilities'][eid].items())
    choices = [(rid, p) for rid, p in choices if p > 0]
    for sequence, depart in enumerate(arrivals(config, eid)):
        value, cumulative = chooser.random(), 0.0
        selected = choices[-1][0]
        for rid, probability in choices:
            cumulative += probability
            if value < cumulative:
                selected = rid
                break
        route = route_by_id[selected]
        yield (depart, eid, sequence, dict(depart_s=depart, entry_id=eid, exit_id=route['exit_id'],
                                         route_id=selected, vehicle_type=config['vehicle_type']))


def load_catalog(map_root, map_id):
    if map_id not in MAP_IDS:
        raise ValueError('unsupported map_id')
    from traffic_demand.route_adapter import build_od_catalog
    adapter = build_od_catalog(Path(map_root) / map_id)
    entries, routes = catalogs(adapter)
    return adapter['opendrive_sha256'], entries, routes


def write_template(map_root, map_id, output, route_mode='catalog'):
    if route_mode == 'random_turns':
        import carla
        from .trip_generation import make_template, entry_catalog
        from .random_turns import RandomTurnPlanner
        from traffic_demand.route_adapter.adapter import read_map
        raw, design, sha = read_map(Path(map_root)/map_id)
        planner = RandomTurnPlanner(carla.Map('offline_template',raw.decode('utf-8-sig')),design)
        output = Path(output)
        companion = output.with_name(output.stem+'.entries.json')
        if output.exists() or companion.exists(): raise ValueError('output exists')
        output.parent.mkdir(parents=True,exist_ok=True)
        output.write_bytes(encoded(make_template(map_id,sha,planner)))
        companion.write_bytes(encoded(entry_catalog(planner)))
        return output
    if route_mode != 'catalog': raise ValueError('unknown route_mode')
    map_hash, entries, routes = load_catalog(map_root, map_id)
    output = Path(output)
    catalog_path = output.with_name(output.stem + '.entries.json')
    if output.exists() or catalog_path.exists():
        raise ValueError('template or companion entry catalog already exists')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(encoded(template(map_id, map_hash, entries, routes)))
    catalog_path.write_bytes(encoded(entries))
    return output


def generate(config, map_root, output):
    if not isinstance(config, dict):
        raise ValueError('config must be an object')
    if config.get('schema_version') == 'traffic_demand.config.2':
        from .trip_generation import generate_trips
        return generate_trips(config,map_root,output)
    if config.get('route_mode', 'catalog') == 'random_turns':
        bundle = Path(config['route_bundle'])
        if (bundle / 'manifest.json').exists():
            from traffic_demand.runtime.scenario import validate_scenario
            validated = validate_scenario(bundle, map_root)
            data = dict(map_sha256=validated['manifest']['map_sha256'],
                        route_catalog=list(validated['routes'].values()))
        else:
            data = json.loads((bundle / 'routes.json').read_text(encoding='utf-8'))
        map_hash = data['map_sha256']
        entries, routes = catalogs({'entries': [{'road_id': r['origin'], 'lane_id': r['lane']} for r in data['route_catalog']],
                                   'route_catalog': data['route_catalog']})
    else:
        map_hash, entries, routes = load_catalog(map_root, config.get('map_id'))
    resolved = resolve(config, config['map_id'], map_hash, entries, routes)
    return export(config, resolved, entries, routes, output)


def export(config, resolved, entries, routes, output):
    output = Path(output)
    if output.exists():
        raise ValueError('output already exists; frozen scenarios are never overwritten')
    output.parent.mkdir(parents=True, exist_ok=True)
    route_by_id = {r['route_id']: r for r in routes}
    by_entry = Counter({e['entry_id']: 0 for e in entries})
    by_route = Counter({r['route_id']: 0 for r in routes})
    by_exit, by_minute = Counter(), Counter()
    count, first, last = 0, None, None
    # Temporary sibling directory prevents failed exports from appearing complete.
    with tempfile.TemporaryDirectory(prefix='.demand-', dir=str(output.parent)) as tmp:
        folder = Path(tmp) / 'scenario'
        folder.mkdir()
        for name, value in [('resolved_config.json', resolved), ('entry_catalog.json', entries),
                            ('route_catalog.json', routes)]:
            (folder / name).write_bytes(encoded(value))
        demand_hash = hashlib.sha256()
        streams = [entry_rows(resolved, eid, route_by_id) for eid in sorted(by_entry)]
        with (folder / 'demand.jsonl').open('wb') as handle:
            for depart, eid, sequence, row in heapq.merge(*streams):
                count += 1
                row['vehicle_id'] = 'veh_{:012d}'.format(count)
                data = (json.dumps(row, sort_keys=True, separators=(',', ':'), allow_nan=False) + '\n').encode('utf-8')
                handle.write(data)
                demand_hash.update(data)
                by_entry[eid] += 1
                by_route[row['route_id']] += 1
                by_exit[row['exit_id']] += 1
                by_minute[str(math.floor(depart / 60))] += 1
                first = depart if first is None else first
                last = depart
        expected_routes = {rid: resolved['expected_by_entry'][eid] * p
                           for eid, weights in resolved['route_probabilities'].items() for rid, p in weights.items()}
        summary = dict(expected_total=math.fsum(resolved['expected_by_entry'].values()), actual_total=count,
                       expected_by_entry=resolved['expected_by_entry'], expected_by_route=expected_routes,
                       actual_by_entry=dict(by_entry), actual_by_route=dict(by_route), actual_by_exit=dict(by_exit),
                       actual_by_minute=dict(by_minute), minute_definition='floor(depart_s / 60), scene-relative; omitted bins are zero',
                       first_depart_s=first, last_depart_s=last)
        (folder / 'demand_summary.json').write_bytes(encoded(summary))
        hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                  for p in folder.iterdir() if p.name != 'demand.jsonl'}
        hashes['demand.jsonl'] = demand_hash.hexdigest()
        manifest = dict(schema_version='traffic_demand.scenario.1', generator_version=VERSION,
                        algorithm='integrated-intensity-v1; deterministic thresholds 0.5+n; heap merge (depart,entry,sequence)',
                        rng_rule=RNG_RULE, seed=resolved['seed'], map_id=resolved['map_id'],
                        map_sha256=resolved['map_sha256'], route_catalog_sha256=hashes['route_catalog.json'],
                        config_sha256=digest(config), config_hash_rule='canonical UTF-8 sorted indented JSON plus LF',
                        time_unit='simulation_seconds_relative_to_initialized_scene', files_sha256=hashes)
        (folder / 'manifest.json').write_bytes(encoded(manifest))
        folder.rename(output)
    return summary
