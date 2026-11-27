"""Fixed-route bottleneck estimate; not a spillback simulation or capacity proof."""
import math
from collections import Counter
from .config import catalogs, digest, template
from traffic_demand.runtime.network_signals import validate_plan, positive


def calibrate(parameters, observations, evidence_sha256):
    """Consume explicit queued/unblocked measurements, not uncongested arrival gaps."""
    import copy
    if observations.get('map_sha256')!=parameters['map_sha256'] or observations.get('plan_sha256')!=parameters['plan_sha256']:
        raise ValueError('measurement map/plan mismatch')
    result=copy.deepcopy(parameters)
    if not observations.get('signals') or set(observations['signals'])-set(parameters['signals']):
        raise ValueError('empty/unknown measured signals')
    for sid,measurements in observations['signals'].items():
        headways=[]
        for sample in measurements.get('headways',[]):
            positive(sample['seconds'],'measured headway')
            if sample.get('queued') is True and sample.get('downstream_clear') is True and sample.get('queue_position',0)>=4:
                headways.append(sample['seconds'])
        losses=measurements.get('startup_lost_s',[])
        for loss in losses:positive(loss,'measured startup loss',zero=True)
        if len(headways)<5 or len(losses)<3:
            raise ValueError('need >=5 queued/unblocked headways from queue position >=4 and >=3 startup losses: '+sid)
        entry=result['signals'][sid]
        entry.update(headway_s=sum(headways)/len(headways),startup_lost_s=sum(losses)/len(losses),
            status='measured',evidence=dict(observations_sha256=evidence_sha256,headway_samples=len(headways),startup_samples=len(losses)))
        # Old effective fractions must not silently survive a new calibration.
        entry.pop('effective_green_fraction',None)
        cycles=measurements.get('cycles',[])
        if cycles:
            if len(cycles)<3:raise ValueError('need >=3 effective-green cycle observations')
            for cycle in cycles:
                positive(cycle['cycle_s'],'measured cycle')
                positive(cycle['effective_green_s'],'effective green',zero=True)
                if cycle['effective_green_s']>cycle['cycle_s']:raise ValueError('effective green exceeds cycle')
            entry['effective_green_fraction']=sum(c['effective_green_s'] for c in cycles)/sum(c['cycle_s'] for c in cycles)
    result['note']='Measured parameters for supplied lanes only; unmeasured lanes retain assumed status. Network capacity still requires independent dynamic validation.'
    return result


def storage_occupancy(storage, counts):
    """Snapshot vehicles per geometric lane storage; never substitute for v/c."""
    result=[]
    keys={'{}:{}'.format(l['road_id'],l['lane_id']) for l in storage}
    if set(counts)-keys:raise ValueError('occupancy contains unknown lanes')
    for lane in storage:
        key='{}:{}'.format(lane['road_id'],lane['lane_id'])
        n=counts.get(key,0)
        if type(n) is not int or n<0:raise ValueError('occupancy count must be a nonnegative integer')
        k=lane['storage_vehicles']
        result.append(dict(road_id=lane['road_id'],lane_id=lane['lane_id'],vehicles=n,storage_vehicles=k,
                           occupancy_fraction=n/k if k else None))
    return result


def normalize(weights, ids, name):
    if set(weights)!=set(ids):raise ValueError(name+' must explicitly cover every ID')
    for value in weights.values():positive(value,name,zero=True)
    maximum=max(weights.values()) if weights else 0
    if maximum<=0:raise ValueError(name+' has no positive weights')
    scaled={k:v/maximum for k,v in weights.items()}
    total=math.fsum(scaled.values())
    return {k:v/total for k,v in scaled.items()}


def green_fraction(unit, sid, startup_lost_s):
    """Count cyclic green runs, avoiding repeated startup losses for always-green lanes."""
    flags=[s['states'][sid]=='Green' for s in unit['stages']]
    durations=[s['seconds'] for s in unit['stages']]
    if all(flags):return 1.0
    if not any(flags):return 0.0
    # Rotate to a non-green stage so wraparound green blocks remain contiguous.
    start=flags.index(False)
    flags=flags[start:]+flags[:start];durations=durations[start:]+durations[:start]
    total=run=0.
    for flag,seconds in zip(flags+[False],durations+[0]):
        if flag:run+=seconds
        else:
            total+=max(0,run-startup_lost_s);run=0
    return total/unit['nominal_cycle_s']


def estimate(adapter, plan, parameters, distribution, alpha, storage_lanes=None):
    validate_plan(plan)
    if not adapter['passed'] or adapter['opendrive_sha256']!=plan['map_sha256']:
        raise ValueError('adapter/plan map mismatch or adapter failed')
    positive(alpha,'pressure alpha')
    if set(distribution)-{'entry_weights','route_weights'}:
        raise ValueError('unknown demand distribution fields')
    if parameters.get('map_sha256')!=plan['map_sha256'] or parameters.get('plan_sha256')!=plan['plan_sha256']:
        raise ValueError('capacity parameters bound to different map/plan')
    if parameters.get('schema_version')!='traffic_demand.capacity_parameters.1':
        raise ValueError('unknown parameter schema')
    entries,routes=catalogs(adapter)
    route_ids={r['route_id'] for r in routes}
    entry_weights=distribution.get('entry_weights', {e['entry_id']:1 for e in entries})
    weights=normalize(entry_weights,[e['entry_id'] for e in entries],'entry weights')
    supplied=distribution.get('route_weights')
    if supplied is not None and set(supplied)!=route_ids:
        raise ValueError('route weights must explicitly cover all routes')
    probabilities={}
    route_shares={}
    for entry in entries:
        eid=entry['entry_id'];ids=entry['route_ids']
        local=normalize({r:(supplied[r] if supplied is not None else 1) for r in ids},ids,'route weights')
        probabilities[eid]=local
        for rid,share in local.items():route_shares[rid]=weights[eid]*share
    if set(parameters['signals'])!=set(plan['signals']):
        raise ValueError('parameters must cover every signal lane')
    units={s:u for u in plan['units'] for s in u['signal_ids']}
    lane_signals={}
    for sid,c in plan['signals'].items():
        key=(c['road_id'],c['lane_id'])
        if key in lane_signals:raise ValueError('multiple signals on same road/lane need stop-position segmentation')
        lane_signals[key]=sid
    incidence={s:{} for s in plan['signals']}
    for route in routes:
        segments=[]
        for point in route['route']:
            key=(point['road_id'],point['lane_id'])
            if not segments or key!=segments[-1]:segments.append(key)
        if 'signal_lane_visits' in route:
            counts = Counter(lane_signals[tuple(lane)] for lane in route['signal_lane_visits'])
        elif 'movements' in route:
            # A lane used during a lane change is not a stop-line traversal.
            # Explicit, geometrically audited movements preserve repeated visits.
            counts=Counter()
            for move in route['movements']:
                key=(move['road'],move['lane'])
                if key not in lane_signals:
                    raise ValueError('movement has no signal resource: '+str(key))
                sid=lane_signals[key]
                if plan['signals'][sid].get('junction_id')!=move['junction_id']:
                    raise ValueError('movement/signal junction mismatch')
                counts[sid]+=1
        else:
            counts=Counter(lane_signals[k] for k in segments if k in lane_signals)
        for sid,count in counts.items():incidence[sid][route['route_id']]=count
    resources=[]
    for sid,c in plan['signals'].items():
        param=parameters['signals'][sid]
        if param.get('status','assumed') not in ('assumed','measured'):
            raise ValueError('unknown calibration status')
        if param.get('status')=='measured' and not param.get('evidence'):
            raise ValueError('measured parameters require evidence metadata')
        headway=positive(param['headway_s'],'headway')
        lost=positive(param['startup_lost_s'],'startup lost',zero=True)
        # A measured effective-green fraction may include T clearance extensions and usable yellow.
        fraction=param.get('effective_green_fraction')
        if fraction is None:fraction=green_fraction(units[sid],sid,lost)
        positive(fraction,'green fraction',zero=True)
        if fraction>1:raise ValueError('green fraction >1')
        factor=positive(param.get('service_factor',1),'service factor')
        if factor>1:raise ValueError('service factor >1')
        capacity=3600/headway*fraction*factor
        load=sum(route_shares[r]*n for r,n in incidence[sid].items())
        if load and capacity<=0:raise ValueError('positive demand assigned to zero-service lane: '+sid)
        resources.append(dict(signal_id=sid,unit_id=units[sid]['unit_id'],road_id=c['road_id'],lane_id=c['lane_id'],
            saturation_flow_vph=3600/headway,effective_green_fraction=fraction,service_factor=factor,
            capacity_vph=capacity,visits_per_external_trip=load,
            external_capacity_vph=capacity/load if load else None,
            route_visit_counts=incidence[sid],parameter_status=param.get('status','assumed')))
    limits=[r['external_capacity_vph'] for r in resources if r['external_capacity_vph'] is not None]
    if not limits:raise ValueError('no signal resources touched by demand; cannot estimate capacity')
    capacity=min(limits);target=alpha*capacity
    if not math.isfinite(target):raise ValueError('target flow overflow')
    for r in resources:
        r['target_flow_vph']=target*r['visits_per_external_trip']
        r['target_degree_of_saturation']=r['target_flow_vph']/r['capacity_vph'] if r['capacity_vph'] else None
    car_length=positive(parameters.get('vehicle_length_m',4.7),'vehicle length')
    gap=positive(parameters.get('jam_gap_m',3),'jam gap',zero=True)
    storage=[dict(lane,storage_vehicles=math.floor(lane['usable_length_m']/(car_length+gap))) for lane in (storage_lanes or [])]
    return dict(schema_version='traffic_demand.capacity_estimate.1',map_sha256=plan['map_sha256'],
        plan_sha256=plan['plan_sha256'],route_catalog_sha256=digest(routes),parameters_sha256=digest(parameters),
        distribution_sha256=digest(distribution),alpha=alpha,estimated_capacity_vph=capacity,target_total_vph=target,
        entry_rates_vph={e:target*w for e,w in weights.items()},route_probabilities=probabilities,
        route_shares=route_shares,resources=resources,storage=storage,
        bottleneck_signal_ids=[r['signal_id'] for r in resources if r['external_capacity_vph'] is not None and math.isclose(r['external_capacity_vph'],capacity)],
        validated_network_capacity=False,
        all_service_parameters_measured=all(parameters['signals'][r['signal_id']].get('status')=='measured' for r in resources if r['visits_per_external_trip']>0),
        limitations=['Signal-lane bottleneck approximation; unsignalized merges, offsets, spillback and route interactions require dynamic validation.',
            'T nominal cycle excludes demand-dependent clearance extensions unless measured effective fractions are supplied.',
            'Storage is geometric lane space, not independently additive external throughput. No universal low/high/overload certification.'])


def demand_config(report,adapter,duration_s=900,seed=42):
    positive(duration_s,'duration')
    if type(seed) is not int:raise ValueError('seed must be integer')
    entries,routes=catalogs(adapter)
    config=template(adapter['map_name'],adapter['opendrive_sha256'],entries,routes)
    config.update(duration_s=duration_s,seed=seed,arrival_model='deterministic',profile='normal',demand_scale=1.,
                  entry_rates_vph=report['entry_rates_vph'],od_profile='weighted',
                  route_weights={r:p for local in report['route_probabilities'].values() for r,p in local.items()})
    return config
