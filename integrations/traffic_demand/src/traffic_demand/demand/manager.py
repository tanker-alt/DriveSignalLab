"""Deterministic continuous-demand manager for the traffic-flow work package."""
import json, random
import math
from dataclasses import dataclass, asdict
from pathlib import Path

@dataclass
class Demand:
    demand_id: str; arrival_s: float; origin: str; destination: str; lane: int; blueprint: str; seed: int
    route_id: str = None
    destination_lane: int = None

class TrafficFlowManager:
    def __init__(self, seed=42, warmup_s=120, measurement_s=600, drain_s=180):
        self.rng=random.Random(seed); self.seed=seed; self.warmup_s=warmup_s; self.measurement_s=measurement_s; self.drain_s=drain_s
        self.schedule=[]; self.external_waiting=[]; self.admitted=[]; self.completed=[]; self.in_network=[]; self.active={}; self.timeseries=[]
    def tick(self, sim_time, try_spawn, destroy, is_complete):
        known={x['demand_id'] for x in self.admitted}
        for d in self.schedule:
            if d.arrival_s <= sim_time and d.demand_id not in known:
                actor_id=try_spawn(d)
                if actor_id is None:
                    if not any(x['demand_id']==d.demand_id for x in self.external_waiting): self.defer(d)
                else:
                    self.external_waiting=[x for x in self.external_waiting if x['demand_id']!=d.demand_id]
                    self.admit(d,actor_id); self.active[d.demand_id]=(actor_id,sim_time)
        for did,(actor_id,start) in list(self.active.items()):
            if is_complete(actor_id):
                destroy(actor_id); self.complete(did,sim_time); del self.active[did]
        snap=self.snapshot(sim_time); self.timeseries.append(snap); return snap
    def build_schedule(self, rate_vph, origin='west', destination='east', lane=-1, blueprint='vehicle.tesla.model3', routes=None):
        if not math.isfinite(rate_vph) or rate_vph <= 0:
            raise ValueError('rate_vph must be finite and positive')
        if self.schedule:
            raise ValueError('Schedule already frozen')
        if routes is not None and not routes:
            raise ValueError('Empty route catalog')
        interval=3600.0/float(rate_vph); t=0.; i=0
        while t < self.warmup_s+self.measurement_s:
            if routes:
                r=routes[i % len(routes)]
                o,d,l=r.get('origin',origin),r.get('destination',destination),r.get('lane',lane)
            else:o,d,l=origin,destination,lane
            self.schedule.append(Demand(f'd{i:05d}',t,o,d,l,blueprint,self.seed,
                r.get('route_id') if routes else None,r.get('destination_lane') if routes else None)); t+=interval; i+=1
        return self.schedule
    def admit(self, demand, actor_id):
        self.admitted.append({'demand_id':demand.demand_id,'actor_id':actor_id,'arrival_s':demand.arrival_s})
    def defer(self, demand, reason='spawn_blocked'):
        self.external_waiting.append({'demand_id':demand.demand_id,'arrival_s':demand.arrival_s,'reason':reason})
    def complete(self, demand_id, exit_s): self.completed.append({'demand_id':demand_id,'exit_s':exit_s})
    def snapshot(self, sim_time):
        completed={x['demand_id'] for x in self.completed}; admitted={x['demand_id'] for x in self.admitted}; waiting={x['demand_id'] for x in self.external_waiting}
        due=sum(d.arrival_s<=sim_time for d in self.schedule)
        return {'sim_time':sim_time,'scheduled':len(self.schedule),'demand':due,'admitted':len(admitted),'completed':len(completed),'in_network':len(admitted-completed),'external_waiting':len(waiting),'conservation_ok':due==len(admitted-completed)+len(completed)+len(waiting)}
    def write_manifest(self, path):
        Path(path).write_text(json.dumps({'schema_version':'mdrive_bucket.traffic_flow.1','seed':self.seed,'timing':{'warmup_s':self.warmup_s,'measurement_s':self.measurement_s,'drain_s':self.drain_s},'demand_schedule':[asdict(x) if hasattr(x,'__dataclass_fields__') else x for x in self.schedule],'admitted':self.admitted,'completed':self.completed,'external_waiting':self.external_waiting,'timeseries':self.timeseries},indent=2),encoding='utf-8')
