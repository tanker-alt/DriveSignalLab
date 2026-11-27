"""Build assumed-pressure experiments using the main project's signal policies."""
import sys
from pathlib import Path
import carla

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from traffic_demand.demand.config import catalogs, digest, encoded, read_config
from traffic_demand.demand.capacity import estimate
from traffic_demand.demand.generator import export
from traffic_demand.demand.pressure import empirical_distribution, pressure_config, realization_report
from traffic_demand.demand.config import resolve
from traffic_demand.demand.trip_generation import generate_trips,make_template
from traffic_demand.demand.random_turns import RandomTurnPlanner
from traffic_demand.route_adapter.adapter import read_map
from traffic_demand.runtime.network_signals import validate_plan
from traffic_demand.runtime.scenario import demand_rows,validate_scenario

def write(path,value):
    path.write_bytes(encoded(value))

def main(root,map_name):
    maps=root/'maps/baselines'
    raw,design,sha=read_map(maps/map_name)
    out=root/'outputs/matrix'/map_name
    out.mkdir(parents=True)
    plan=read_config(root/'configs/signals'/f'{map_name}.json')
    validate_plan(plan,design)
    write(out/'signal_plan.json',plan)
    params=dict(schema_version='traffic_demand.capacity_parameters.1',map_sha256=sha,
        plan_sha256=plan['plan_sha256'],vehicle_length_m=4.7,jam_gap_m=3,
        signals={sid:dict(headway_s=2,startup_lost_s=2,service_factor=1,status='assumed',evidence=None)
                 for sid in plan['signals']})
    write(out/'parameters.json',params)
    source=out/'source'
    planner=RandomTurnPlanner(carla.Map(map_name,raw.decode('utf-8-sig')),design)
    template=make_template(map_name,sha,planner)
    template.update(duration_s=600,arrival_model='deterministic',
                    entry_rates_vph={e:240 for e in template['entry_rates_vph']})
    generated=generate_trips(template,maps,source)
    print(map_name,'source', generated['actual_total'],'vehicles',generated['lane_change_count'],'changes',flush=True)
    audit=validate_scenario(source,maps)
    routes=list(audit['routes'].values())
    adapter=dict(passed=True,map_name=map_name,opendrive_sha256=sha,
                 entries=[dict(road_id=r,lane_id=l) for r,l in sorted({(r['origin'],r['lane']) for r in routes})],
                 route_catalog=routes)
    entries,routes=catalogs(adapter)
    distribution=empirical_distribution(entries,routes,demand_rows(source),None)
    write(out/'distribution.json',distribution)
    for label,alpha,duration in [('smoke',.5,150),('a050',.5,1800),('a080',.8,1800),('a100',1.,1800),('a120',1.2,1800)]:
        reference=estimate(adapter,plan,params,distribution,alpha)
        config=pressure_config(adapter,reference,source,duration,42,'deterministic')
        stage=out/label
        stage.mkdir()
        scenario=stage/'scenario'
        resolved=resolve(config,map_name,sha,entries,routes)
        summary=export(config,resolved,entries,routes,scenario)
        realized=realization_report(adapter,plan,params,reference,summary,demand_rows(scenario),duration)
        write(stage/'reference_estimate.json',reference)
        write(stage/'realization.json',realized)
        manifest=read_config(scenario/'manifest.json')
        manifest['required_signal_plan_sha256']=plan['plan_sha256']
        manifest['capacity_estimate_sha256']=digest(reference)
        write(scenario/'manifest.json',manifest)
        print(map_name,label,{k:realized[k] for k in ('actual_total','requested_alpha','reference_capacity_vph','realized_alpha')},
              'bottlenecks',reference['bottleneck_signal_ids'],flush=True)

if __name__=='__main__':
    main(Path(__file__).resolve().parents[1],sys.argv[1])
