"""Validate all frozen inputs before touching a running simulator."""
import hashlib
import json
import math
from pathlib import Path
from traffic_demand.maps import MAP_IDS
from traffic_demand.demand.config import read_config, digest


def file_hash(path):
    result = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(block)
    return result.hexdigest()


def demand_rows(folder):
    with (Path(folder)/'demand.jsonl').open(encoding='utf-8') as stream:
        for line in stream:
            yield json.loads(line)


def same_route_geometry(recorded, rebuilt):
    """Allow sub-millimetre CARLA sampling drift for frozen legacy routes."""
    recorded_points, rebuilt_points = recorded['route'], rebuilt['route']
    if len(recorded_points) != len(rebuilt_points):
        return False
    if recorded.keys() != rebuilt.keys() or any(recorded[key] != rebuilt[key] for key in recorded if key != 'route'):
        return False
    tolerances = {'x': .0001, 'y': .0001, 'z': .0001, 's': .0001, 'yaw': .001}
    return all(
        original.keys() == sample.keys() and all(
            type(original[key]) in (float, int)
            and math.isclose(original[key], sample[key], rel_tol=0., abs_tol=tolerances[key])
            if key in tolerances else original[key] == sample[key]
            for key in original)
        for original, sample in zip(recorded_points, rebuilt_points)
    )


def validate_scenario(folder, map_root):
    folder = Path(folder)
    manifest = read_config(folder/'manifest.json')
    if manifest['schema_version'] != 'traffic_demand.scenario.1':
        raise ValueError('unsupported scenario schema')
    names = {'resolved_config.json', 'entry_catalog.json', 'route_catalog.json',
             'demand.jsonl', 'demand_summary.json'}
    if set(manifest['files_sha256']) != names:
        raise ValueError('scenario manifest file set mismatch')
    for name in names:
        if file_hash(folder/name) != manifest['files_sha256'][name]:
            raise ValueError('frozen scenario hash mismatch: ' + name)
    config = read_config(folder/'resolved_config.json')
    map_id = manifest['map_id']
    if map_id not in MAP_IDS or config['map_id'] != map_id:
        raise ValueError('unsupported/mismatched map')
    map_dir = Path(map_root)/map_id
    from traffic_demand.route_adapter.adapter import read_map
    raw, design, map_hash = read_map(map_dir)
    if map_hash != manifest['map_sha256'] or map_hash != config['map_sha256']:
        raise ValueError('scenario map hash mismatch')
    from traffic_demand.demand.config import catalogs
    if config.get('route_mode', 'catalog') == 'random_turns':
        # Random-turn scenarios intentionally carry a generated route catalog
        # with lane changes. Validate each route against the frozen map rather
        # than comparing it to the no-lane-change baseline catalog.
        routes = read_config(folder/'route_catalog.json')
        entries = read_config(folder/'entry_catalog.json')
        import carla
        from traffic_demand.demand.random_turns import RandomTurnPlanner, route_geometry
        road_map = carla.Map('offline_scenario', raw.decode('utf-8-sig'))
        planner = RandomTurnPlanner(road_map, design)
        ids = set()
        for route in routes:
            if route['route_id'] in ids:
                raise ValueError('duplicate random route ID')
            ids.add(route['route_id'])
            if not route.get('movements') or any(m not in design['movements'] for m in route['movements']):
                raise ValueError('route contains unknown movement')
            # Bind movement labels, required lane changes and exit to actual
            # map geometry; file hashes alone cannot establish these semantics.
            distance = route.get('lane_change_m',35.)
            if config.get('schema_version') == 'traffic_demand.config.2':
                if distance != config['routing']['lane_change_m'] or len(route['movements']) > config['routing']['max_junctions']:
                    raise ValueError('route does not match generation geometry/termination settings')
            rebuilt = route_geometry(road_map, design, route['movements'],distance)
            if digest(rebuilt) != digest(route) and not same_route_geometry(route, rebuilt):
                raise ValueError('route geometry/metadata differs from planned movements')
            planner.audit(route)
        expected_entries, _ = catalogs(dict(entries=[dict(road_id=r['origin'], lane_id=r['lane']) for r in routes],
                                            route_catalog=routes))
        if config.get('schema_version') == 'traffic_demand.config.2':
            from traffic_demand.demand.trip_generation import entry_catalog
            expected_entries = entry_catalog(planner,routes)
        if digest(entries) != digest(expected_entries):
            raise ValueError('random_turns entry catalog differs from route boundaries')
    else:
        from traffic_demand.route_adapter import build_od_catalog
        entries, routes = catalogs(build_od_catalog(map_dir))
        if (digest(routes) != manifest['route_catalog_sha256'] or
                digest(routes) != config['route_catalog_sha256'] or
                digest(entries) != manifest['files_sha256']['entry_catalog.json']):
            raise ValueError('frozen routes/entries differ from audited map')
    if digest(routes) != manifest['route_catalog_sha256'] or digest(routes) != config['route_catalog_sha256']:
        raise ValueError('frozen route catalog hash mismatch')
    route_by_id = {r['route_id']: r for r in routes}
    previous = None
    count = 0
    begin, end = config['begin_s'], config['begin_s'] + config['duration_s']
    for count, row in enumerate(demand_rows(folder), 1):
        if set(row) != {'vehicle_id', 'depart_s', 'entry_id', 'exit_id', 'route_id', 'vehicle_type'}:
            raise ValueError('invalid demand row fields')
        depart = row['depart_s']
        if (type(depart) not in (int, float) or not math.isfinite(depart) or
                not begin <= depart < end or row['vehicle_id'] != 'veh_{:012d}'.format(count)):
            raise ValueError('invalid time or stable vehicle ID at row {}'.format(count))
        route = route_by_id.get(row['route_id'])
        if not route or row['entry_id'] != route['entry_id'] or row['exit_id'] != route['exit_id']:
            raise ValueError('invalid frozen route reference')
        if row['vehicle_type'] != 'passenger':
            raise ValueError('unsupported vehicle type')
        key = (depart, row['entry_id'])
        if previous is not None and key < previous:
            raise ValueError('unsorted demand')
        previous = key
    summary = read_config(folder/'demand_summary.json')
    if summary['actual_total'] != count:
        raise ValueError('demand count mismatch')
    return dict(folder=folder, manifest=manifest, config=config, routes=route_by_id,
                map_dir=map_dir, raw=raw, design=design, total=count, end_s=end)
