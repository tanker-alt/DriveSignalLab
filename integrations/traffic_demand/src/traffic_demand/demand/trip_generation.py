"""Config v2: independent arrival streams followed by complete per-trip route sampling."""
import hashlib
import heapq
import json
import math
import tempfile
from collections import Counter
from pathlib import Path
from traffic_demand.maps import MAP_IDS
from .config import boundary_id, digest, encoded, number, resolve, template
from .random_turns import RandomTurnPlanner, route_geometry

SCHEMA = 'traffic_demand.config.2'
DEFAULT_ROUTING = dict(policy='uniform', lane_change_m=35., max_junctions=12,
                       max_attempts_per_trip=1000, max_unique_routes=10000,
                       require_movement_coverage=False)


def entry_catalog(planner, routes=()):
    return [dict(entry_id=boundary_id(road, -1), display_name=boundary_id(road, -1), road_id=road,
                 lane_ids=sorted({m['lane'] for m in planner.moves[road]}),
                 route_ids=sorted(r['route_id'] for r in routes if r['origin'] == road))
            for road in sorted(planner.entries, key=lambda r: boundary_id(r, -1))]


def make_template(map_id, map_hash, planner):
    entries = entry_catalog(planner)
    config = template(map_id, map_hash, entries, [])
    config.pop('route_catalog_sha256')
    config.pop('od_profile')
    config.update(schema_version=SCHEMA, route_mode='random_turns', routing=dict(DEFAULT_ROUTING))
    return config


def resolve_trip_config(config, map_id, map_hash, planner):
    expected = make_template(map_id, map_hash, planner)
    if not isinstance(config, dict) or set(expected)-set(config) or set(config)-set(expected)-{'time_profile'}:
        raise ValueError('v2 missing/unknown fields; route_bundle/route_weights are v1 frozen-catalog options')
    if config['schema_version'] != SCHEMA or config['route_mode'] != 'random_turns':
        raise ValueError('v2 requires random_turns')
    routing = config['routing']
    if not isinstance(routing, dict) or set(routing)-set(DEFAULT_ROUTING)-{'turn_weights', 'junction_turn_weights'}:
        raise ValueError('unknown routing fields')
    options = dict(DEFAULT_ROUTING, **routing)
    if options['policy'] not in ('uniform', 'weighted'):
        raise ValueError('unsupported routing policy; representative-path preference is not implemented')
    if options['policy'] == 'uniform' and ('turn_weights' in routing or 'junction_turn_weights' in routing):
        raise ValueError('uniform policy rejects turn weights')
    if options['policy'] == 'weighted' and 'turn_weights' not in routing:
        raise ValueError('weighted policy requires explicit turn_weights')
    number(options['lane_change_m'], 'lane_change_m', positive=True)
    if not 5 <= options['lane_change_m'] <= 200:
        raise ValueError('lane_change_m must be in [5,200] for supported baseline geometry')
    for key, maximum in [('max_junctions', 100), ('max_attempts_per_trip', 10000), ('max_unique_routes', 100000)]:
        if type(options[key]) is not int or not 1 <= options[key] <= maximum:
            raise ValueError(key+' must be a bounded positive integer')
    if type(options['require_movement_coverage']) is not bool:
        raise ValueError('require_movement_coverage must be boolean')
    def weights(value):
        if not isinstance(value, dict) or set(value) != {'left','straight','right'}:
            raise ValueError('turn_weights requires left/straight/right')
        for k, v in value.items(): number(v, k+' weight')
        if max(value.values()) <= 0: raise ValueError('turn weights cannot all be zero')
        return value
    default = weights(options.get('turn_weights', dict(left=1, straight=1, right=1)))
    overrides = options.get('junction_turn_weights', {})
    jids = {str(m['junction_id']) for m in planner.design['movements']}
    if not isinstance(overrides, dict) or set(overrides)-jids:
        raise ValueError('unknown junction_turn_weights junction')
    per_junction = {j: weights(overrides.get(j, default)) for j in sorted(jids)}
    # Reuse the validated v1 intensity contract; placeholders never reach output
    # or random sampling. Arrival semantics remain identical across modes.
    entries = entry_catalog(planner)
    fake_routes = [dict(route_id=e['entry_id']) for e in entries]
    fake_entries = [dict(e, route_ids=[e['entry_id']]) for e in entries]
    legacy = {k: v for k, v in config.items() if k not in ('routing', 'route_mode')}
    legacy.update(schema_version='traffic_demand.config.1', route_catalog_sha256=digest(fake_routes), od_profile='balanced')
    shared = resolve(legacy, map_id, map_hash, fake_entries, fake_routes)
    result = dict(config)
    for key in ('preset_version','profile_multiplier','resolved_multiplier','time_profile',
                'effective_entry_rates_vph','expected_by_entry'):
        result[key] = shared[key]
    result.update(routing=options, resolved_turn_weights=per_junction)
    return result


def route_statistics(routes, counts, design):
    entries, exits, entry_lanes, exit_lanes, lanes, movements, junctions = (Counter() for _ in range(7))
    lengths, loops, changes = [], 0, 0
    for route in routes:
        n = counts.get(route['route_id'], 0)
        entries[route['entry_id']] += n
        exits[route['exit_id']] += n
        entry_lanes['{}:{}'.format(route['origin'],route['lane'])] += n
        exit_lanes['{}:{}'.format(route['destination'],route['destination_lane'])] += n
        js = []
        for road, lane in route.get('signal_lane_visits', [(m['road'], m['lane']) for m in route['movements']]):
            lanes['{}:{}'.format(road,lane)] += n
        for m in route['movements']:
            movements['{}:{}:{}'.format(m['junction_id'],m['road'],m['movement'])] += n
            junctions['{}:{}'.format(m['junction_id'],m['movement'])] += n
            js.append(m['junction_id'])
        loops += n*int(len(js) != len(set(js)))
        changes += n*len(route['lane_changes'])
        length = sum(math.hypot(a['x']-b['x'],a['y']-b['y']) for a,b in zip(route['route'],route['route'][1:]))
        if n: lengths.append((length,n))
    missing = [m for m in design['movements'] if not movements['{}:{}:{}'.format(m['junction_id'],m['road'],m['movement'])]]
    total = sum(counts.values())
    return dict(actual_by_entry=dict(entries), actual_by_exit=dict(exits), actual_by_entry_lane=dict(entry_lanes),
        actual_by_exit_lane=dict(exit_lanes), stopline_lane_visits=dict(lanes), movement_counts=dict(movements),
        junction_turn_counts=dict(junctions), missing_movements=missing, coverage_passed=not missing,
        trips_with_repeated_junctions=loops, lane_change_count=changes, used_route_count=sum(n>0 for n in counts.values()),
        trip_length_m=dict(mean=sum(l*n for l,n in lengths)/total if total else None,
                           minimum=min((l for l,n in lengths), default=None), maximum=max((l for l,n in lengths), default=None)))


def generate_trips(config, map_root, output):
    import carla
    from .generator import arrivals, rng, RNG_RULE
    from traffic_demand.route_adapter.adapter import read_map
    output = Path(output)
    if output.exists(): raise ValueError('output exists; frozen scenarios are never overwritten')
    if config.get('map_id') not in MAP_IDS: raise ValueError('unsupported map')
    raw, design, sha = read_map(Path(map_root)/config['map_id'])
    planner = RandomTurnPlanner(carla.Map('offline_trip_generation',raw.decode('utf-8-sig')),design)
    resolved = resolve_trip_config(config, config['map_id'], sha, planner)
    options = resolved['routing']
    entries = entry_catalog(planner)
    sources = {e['entry_id']:rng(config['seed'],e['entry_id'],'route') for e in entries}
    road_by_entry = {e['entry_id']:e['road_id'] for e in entries}
    def times(eid):
        for seq, t in enumerate(arrivals(resolved,eid)): yield t,eid,seq
    routes, counts, rejects, attempts_by_entry, minutes = {}, Counter(), Counter(), Counter(), Counter()
    count, first, last = 0, None, None
    output.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.trips-',dir=str(output.parent)) as tmp:
        folder=Path(tmp)/'scenario';folder.mkdir()
        with (folder/'demand.jsonl').open('wb') as stream:
            for depart,eid,sequence in heapq.merge(*(times(e['entry_id']) for e in entries)):
                for attempt in range(options['max_attempts_per_trip']):
                    selected,reason=planner.sample(road_by_entry[eid],sources[eid],options['max_junctions'],
                        options['lane_change_m'],resolved['resolved_turn_weights'])
                    if reason:
                        rejects[reason]+=1;attempts_by_entry[eid]+=1;continue
                    break
                else: raise ValueError('bounded route sampling exhausted for {} trip {}; rejected={}'.format(eid,sequence,dict(rejects)))
                key=digest(selected if options['lane_change_m']==35 else [selected,options['lane_change_m']])[:20]
                rid='random_'+key
                if rid not in routes:
                    if len(routes)>=options['max_unique_routes']: raise ValueError('max_unique_routes exceeded; no trips silently dropped')
                    route=route_geometry(planner.map,design,selected,options['lane_change_m'])
                    planner.audit(route);routes[rid]=route
                route=routes[rid];count+=1;counts[rid]+=1;minutes[str(math.floor(depart/60))]+=1
                row=dict(vehicle_id='veh_{:012d}'.format(count),depart_s=depart,entry_id=eid,
                         exit_id=route['exit_id'],route_id=rid,vehicle_type=config['vehicle_type'])
                stream.write((json.dumps(row,sort_keys=True,separators=(',',':'),allow_nan=False)+'\n').encode('utf-8'))
                first=depart if first is None else first;last=depart
        routes=[routes[k] for k in sorted(routes)]
        entries=entry_catalog(planner,routes)
        stats=route_statistics(routes,counts,design)
        if options['require_movement_coverage'] and not stats['coverage_passed']:
            raise ValueError('movement coverage failed: {} missing; seed unchanged'.format(len(stats['missing_movements'])))
        resolved['route_catalog_sha256']=digest(routes)
        summary=dict(expected_total=math.fsum(resolved['expected_by_entry'].values()),actual_total=count,
            expected_by_entry=resolved['expected_by_entry'],actual_by_route=dict(counts),actual_by_minute=dict(minutes),
            first_depart_s=first,last_depart_s=last,rejected_attempts=dict(rejects),rejected_by_entry=dict(attempts_by_entry),
            route_sampling='per-trip feasible turn inverse CDF then uniform feasible lane; whole-trip rejection at limit',
            distribution_limitation='Whole-trip rejection conditions the accepted distribution; no exact turn proportions promised.',**stats)
        summary['actual_by_entry']={e['entry_id']:stats['actual_by_entry'].get(e['entry_id'],0) for e in entries}
        for name,value in [('resolved_config.json',resolved),('entry_catalog.json',entries),
                           ('route_catalog.json',routes),('demand_summary.json',summary)]:
            (folder/name).write_bytes(encoded(value))
        hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in folder.iterdir()}
        manifest=dict(schema_version='traffic_demand.scenario.1',generator_version='2.0.0',map_id=config['map_id'],
            map_sha256=sha,seed=config['seed'],config_sha256=digest(config),route_catalog_sha256=digest(routes),
            files_sha256=hashes,rng_rule=RNG_RULE,algorithm='integrated-intensity-v1; per-trip-random-turns-v2',
            time_unit='simulation_seconds_relative_to_initialized_scene')
        (folder/'manifest.json').write_bytes(encoded(manifest))
        folder.rename(output)
    return summary
