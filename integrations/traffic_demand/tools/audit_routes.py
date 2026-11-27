"""Offline independent completion check, rebuilding any recovery guidance."""
import sys,pathlib,json,math
folder=pathlib.Path(sys.argv[1]);root=pathlib.Path(sys.argv[2]);sys.path.insert(0,str(root/'src'))
import carla
from traffic_demand.runtime.scenario import validate_scenario
from traffic_demand.runtime.semantic_progress import SemanticProgress,validate_completion
from traffic_demand.route_adapter.route_topology import LaneGraph
from traffic_demand.runtime.dynamic_recovery import RecoveryPlanner
c=json.loads((folder/'run_config.json').read_text());data=validate_scenario(pathlib.Path(c['scenario']),root/'maps/baselines')
m=carla.Map('offline_v8',data['raw'].decode('utf-8-sig'));junctions={}
for route in data['routes'].values():
 for point in route['route']:
  rid=point['road_id']
  if rid not in junctions:
   w=m.get_waypoint_xodr(rid,point['lane_id'],point['s']);junctions[rid]=w.junction_id if w.is_junction else None
expected={rid:SemanticProgress(route['route'],20,junctions) for rid,route in data['routes'].items()};planner=None;checked=[];errors=[]
for l in (folder/'trips.jsonl').open():
 r=json.loads(l)
 if r['completion_status'] not in ('completed', 'diverted_exit'):continue
 try:
  original=expected[r['route_id']];monitor=original
  contract=original.exit_contract
  if r['completion_status']=='diverted_exit':
   evidence=r['diversion']; road,section,lane=evidence['source_lane']
   wp=m.get_waypoint_xodr(road,lane,evidence['source_s'])
   assert wp and wp.section_id==section,'diversion source section mismatch'
   if planner is None:
    planner=RecoveryPlanner.for_design(LaneGraph(m), data['design'])
   points,contract=planner.nearest_exit(wp)
   assert contract==evidence['exit_plane'],'diversion plane mismatch'
   for point in points:
    rid=point['road_id']
    if rid not in junctions:
     w=m.get_waypoint_xodr(rid,point['lane_id'],point['s']);junctions[rid]=w.junction_id if w.is_junction else None
   monitor=SemanticProgress(points,0,junctions,exit_contract=contract)
  elif r.get('replan_history'):
   if planner is None:
    planner=RecoveryPlanner.for_design(LaneGraph(m), data['design'])
   diag=r['replan_history'][-1]['diagnostic'];wp=m.get_waypoint(carla.Location(x=diag['x'],y=diag['y'],z=diag['z']))
   points=planner.route(wp,original.points[-1],keep_approach_lane=r['replan_history'][-1].get('early',False));assert points,'cannot reconstruct recovery'
   for point in points:
    rid=point['road_id']
    if rid not in junctions:
     w=m.get_waypoint_xodr(rid,point['lane_id'],point['s']);junctions[rid]=w.junction_id if w.is_junction else None
   monitor=SemanticProgress(points,0,junctions,exit_contract=original.exit_contract)
  validate_completion(r,monitor)
  assert r['exit_plane_point']==contract,'changed exit contract'
  assert r['exit_plane_index']==monitor.exit_index,'changed progress convention'
  d=r['last_route_diagnostic'];end=contract;dx=math.cos(math.radians(end['yaw']));dy=math.sin(math.radians(end['yaw']))
  along=(d['x']-end['x'])*dx+(d['y']-end['y'])*dy;lat=abs((d['x']-end['x'])*dy-(d['y']-end['y'])*dx)
  assert 0<=along<=21 and lat<2.5,'not in original terminal zone'
  checked.append(r['vehicle_id'])
 except Exception as e:errors.append({'vehicle_id':r['vehicle_id'],'error':str(e)})
print(json.dumps(dict(checked=len(checked),errors=errors),indent=2))

(folder.parent/"route_audit.json").write_text(json.dumps(dict(checked_exits=len(checked), errors=errors, passed=not errors),indent=2))
raise SystemExit(bool(errors))
