"""Topology-bound cross/T/roundabout plans and a single-tick-owner controller.

Rules transcribed from CoDriveSignal InformationCollector controllers. No global
freeze calls, map loading or world.tick calls are made by this module.
"""
import copy
import math
from .signals import NativeSignals
from traffic_demand.demand.config import digest

COMPASS = ('west', 'south', 'east', 'north')


def positive(value, name, zero=False):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0 or (not zero and value == 0):
        raise ValueError('invalid '+name)
    return value


def compile_plan(design, offsets=None, roundabout_phases=None):
    """Map declared topology to phases. Never guess an arm or ring group ID."""
    offsets = offsets or {}
    ring_plans = roundabout_phases or {}
    signals = {str(k): v for k,v in design['signals'].items()}
    junctions = design['junctions']
    if design['config'].get('type') == 'roundabout':
        junctions = [dict(id=junctions[0]['id'], type='roundabout',
                          opendrive_junction_ids=[j['id'] for j in junctions])]
    units, covered = [], set()
    for junction in junctions:
        key = str(junction['id'])
        physical = junction.get('opendrive_junction_ids', [junction['id']])
        local = {s:c for s,c in signals.items() if c['junction_id'] in physical}
        if not local or covered.intersection(local):
            raise ValueError('missing/overlapping signal ownership: '+key)
        lanes = [(c['road_id'], lane) for c in local.values() for lane in c['incoming_lanes']]
        if len(lanes) != len(local) or len(set(lanes)) != len(lanes):
            raise ValueError('one independent signal per incoming lane required: '+key)
        arms = junction.get('arms', {})
        kind = junction.get('type') or ('t' if len(arms)==3 else 'cross' if len(arms)==4 else 'unknown')
        always, phases = [], []
        if kind == 'roundabout':
            raw = ring_plans.get(key)
            if raw is None:
                raise ValueError('explicit roundabout phase plan required for unit '+key)
            groups = {c['signal_group'] for c in local.values()}
            used = set()
            for phase in raw['phases']:
                selected = set(phase['green_groups'])
                if not selected or not selected <= groups:
                    raise ValueError('unknown/empty ring groups: '+key)
                used |= selected
                phases.append(dict(name=phase['name'], green=[s for s,c in local.items() if c['signal_group'] in selected],
                    green_s=positive(phase.get('green_seconds',phase.get('seconds')), 'ring green'),
                    yellow_s=positive(phase.get('yellow_seconds',raw.get('yellow_seconds',3)), 'ring yellow'),
                    red_s=positive(phase.get('all_red_seconds',raw.get('all_red_seconds',1)), 'ring red')))
            if used != groups:
                raise ValueError('ring plan does not cover every group')
        elif kind in ('cross','t'):
            if set(arms)-set(COMPASS) or len(set(arms.values())) != len(arms) or len(arms) != (4 if kind=='cross' else 3):
                raise ValueError('explicit distinct compass arms required')
            moves = [m for m in design['movements'] if m['junction_id'] in physical]
            if set(lanes) != {(m['road'],m['lane']) for m in moves}:
                raise ValueError('movement/signal lane coverage mismatch')
            if any(m['target_road'] not in arms.values() for m in moves):
                raise ValueError('movement leaves local arms')
            if kind == 'cross':
                labels = {}
                for sid,c in local.items():
                    movement = {m['movement'] for m in moves if (m['road'],m['lane']) == (c['road_id'],c['incoming_lanes'][0])}
                    if len(movement)!=1 or not movement <= {'left','straight','right'}:
                        raise ValueError('cross requires dedicated movement lanes')
                    arm = next(a for a,r in arms.items() if r==c['road_id'])
                    labels[sid] = (arm,next(iter(movement)))
                always = [s for s,(_,m) in labels.items() if m=='right']
                for name in ('NS_STRAIGHT','NS_LEFT','EW_STRAIGHT','EW_LEFT'):
                    axis,move = name.split('_')
                    allowed = ('north','south') if axis=='NS' else ('east','west')
                    green = [s for s,(a,m) in labels.items() if a in allowed and m==move.lower()]
                    if not green or any(not any(a==arm and m==move.lower() for a,m in labels.values()) for arm in allowed):
                        raise ValueError('missing cross movement')
                    phases.append(dict(name=name,green=green,green_s=20 if move=='STRAIGHT' else 15,yellow_s=3,red_s=2))
            else:
                missing = next(a for a in COMPASS if a not in arms)
                start = COMPASS.index(missing)
                for arm in [COMPASS[(start+i)%4] for i in (1,2,3)]:
                    lane_ids = {c['incoming_lanes'][0]:s for s,c in local.items() if c['road_id']==arms[arm]}
                    if len(lane_ids)<2 or len({lane>0 for lane in lane_ids}) != 1:
                        raise ValueError('T requires >=2 same-side lanes per approach')
                    free = lane_ids[max(lane_ids,key=abs)]
                    always.append(free)
                    phases.append(dict(name=arm,green=[s for s in lane_ids.values() if s!=free],green_s=12,yellow_s=3,red_s=2))
        else:
            raise ValueError('unsupported junction structure: '+key)
        if len({p['name'] for p in phases}) != len(phases):
            raise ValueError('duplicate phase names')
        if kind=='t' and offsets.get(key,0)!=0:
            raise ValueError('T clearance-dependent controller currently requires offset 0')
        stages = []
        for phase in phases:
            for stage,duration in [('Green',phase['green_s']),('Yellow',phase['yellow_s']),('Red',phase['red_s'])]:
                states = {s:('Green' if s in always else stage if s in phase['green'] else 'Red') for s in local}
                stages.append(dict(name=phase['name']+'_'+stage,seconds=duration,states=states,
                                   clearance=kind=='t' and stage=='Red'))
        units.append(dict(unit_id=key,kind=kind,physical_junction_ids=physical,signal_ids=sorted(local),
            always_green=sorted(always),stages=stages,offset_s=positive(offsets.get(key,0),'offset',zero=True),
            initial_all_red_s=2 if kind in ('t','cross') else 0,max_clearance_wait_s=60,
            nominal_cycle_s=sum(s['seconds'] for s in stages),
            source_policy={'cross':'four protected phases; right always green','t':'three approaches; outermost lane always green; occupancy clearance',
                           'roundabout':'explicit local signal groups; supplied plan, no safety certification'}[kind]))
        covered.update(local)
    if covered != set(signals) or set(offsets)-{u['unit_id'] for u in units} or set(ring_plans)-{u['unit_id'] for u in units if u['kind']=='roundabout'}:
        raise ValueError('unmapped signals or unknown unit configuration')
    result = dict(schema_version='traffic_demand.network_signals.1',map_sha256=design['opendrive_sha256'],
        signals={s:dict(road_id=c['road_id'],lane_id=c['incoming_lanes'][0],junction_id=c['junction_id']) for s,c in signals.items()},
        units=units,dynamic_validated=False,conflict_safety_certified=False)
    result['plan_sha256'] = digest(result)
    return result


def validate_plan(plan, design=None):
    raw = {k:v for k,v in plan.items() if k!='plan_sha256'}
    if plan.get('schema_version')!='traffic_demand.network_signals.1' or digest(raw)!=plan.get('plan_sha256'):
        raise ValueError('signal plan schema/hash mismatch')
    covered=set()
    for unit in plan['units']:
        if unit['kind'] not in ('cross','t','roundabout'):
            raise ValueError('unknown controller kind')
        positive(unit.get('offset_s',0),'offset',zero=True)
        positive(unit.get('initial_all_red_s',0),'initial clearance',zero=True)
        positive(unit.get('max_clearance_wait_s',60),'clearance limit')
        ids=set(unit['signal_ids'])
        if not ids or ids & covered:
            raise ValueError('duplicate/empty unit signal set')
        covered |= ids
        positive(unit['nominal_cycle_s'],'cycle')
        if abs(sum(positive(s['seconds'],'stage') for s in unit['stages'])-unit['nominal_cycle_s'])>1e-8:
            raise ValueError('cycle/stages mismatch')
        for stage in unit['stages']:
            if set(stage['states'])!=ids or not set(stage['states'].values()) <= {'Red','Yellow','Green'}:
                raise ValueError('invalid stage signals/states')
    if covered!=set(plan['signals']):
        raise ValueError('incomplete plan coverage')
    if design is not None:
        expected={str(s):dict(road_id=c['road_id'],lane_id=c['incoming_lanes'][0],junction_id=c['junction_id']) for s,c in design['signals'].items() if len(c['incoming_lanes'])==1}
        if plan['map_sha256']!=design['opendrive_sha256'] or plan['signals']!=expected:
            raise ValueError('signal plan does not match map lanes/hash')


class Schedule:
    """Pure state machine; occupied(unit) must be supplied for T clearance."""
    def __init__(self, plan):
        self.plan=plan
        self.reset()

    def reset(self):
        self.previous=-1
        self.state={u['unit_id']:dict(index=-1,start=0.) for u in self.plan['units']}

    def at(self, now, occupied, on_clearance_timeout=None):
        positive(now,'simulation time',zero=True)
        if now < self.previous:
            raise ValueError('signal clock moved backwards')
        self.previous=now
        result={}
        for unit in self.plan['units']:
            stages=unit['stages']
            if unit['kind']!='t':
                initial=unit['initial_all_red_s']
                if now < initial:
                    result.update({s:('Green' if s in unit['always_green'] else 'Red') for s in unit['signal_ids']})
                    continue
                age=(now-initial+unit['offset_s'])%unit['nominal_cycle_s']
                for stage in stages:
                    if age < stage['seconds']:
                        result.update(stage['states']);break
                    age-=stage['seconds']
                continue
            state=self.state[unit['unit_id']]
            index=state['index']
            duration=unit['initial_all_red_s'] if index<0 else stages[index]['seconds']
            clearance=index<0 or stages[index]['clearance']
            age=now-state['start']
            if age+1e-8 >= duration:
                blocked=clearance and occupied(unit)
                if blocked and age > duration+unit['max_clearance_wait_s']:
                    if on_clearance_timeout is None:
                        raise RuntimeError('T clearance timeout: '+unit['unit_id'])
                    on_clearance_timeout(unit, now, state['start'])
                if not blocked:
                    index=(index+1)%len(stages)
                    state.update(index=index,start=now)
            result.update({s:'Red' for s in unit['signal_ids']} if index<0 else stages[index]['states'])
        return result


class NetworkSignals(NativeSignals):
    def __init__(self,world,design,stop_lines,plan,client=None):
        validate_plan(plan,design)
        super().__init__(world,design,stop_lines)
        self.plan=copy.deepcopy(plan)
        self.client=client
        self.schedule=Schedule(plan)
        self.saved=[]
        self.expected=None
        self.tracked={u['unit_id']:{} for u in plan['units'] if u['kind']=='t'}

    def start(self):
        for light in self.lights.values():
            self.saved.append((light,light.get_state(),light.get_green_time(),light.get_yellow_time(),light.get_red_time()))
            light.set_green_time(1e9);light.set_yellow_time(1e9);light.set_red_time(1e9)

    def reset(self):
        self.schedule.reset()
        self.seen={s:set() for s in self.lights}
        self.previous={}
        self.expected=None

    def occupied_units(self):
        import carla
        if not self.tracked:
            return set()
        road_map = self.world.get_map()
        vehicles = list(self.world.get_actors().filter('vehicle.*'))
        live = {actor.id for actor in vehicles}
        observed = []
        # The world has not ticked. Reuse the same poses and projections for
        # every unit while preserving the original per-junction ownership.
        for actor in vehicles:
            transform = actor.get_transform()
            waypoint = road_map.get_waypoint(transform.location)
            if waypoint is not None:
                observed.append((actor, transform, waypoint))
        occupied = set()
        evidence = {}
        footprint = {}
        for unit in self.plan['units']:
            if unit['kind'] != 't':
                continue
            unit_id = unit['unit_id']
            tracked = self.tracked[unit_id]
            for actor_id in set(tracked) - live:
                del tracked[actor_id]
            lanes = {(self.plan['signals'][s]['road_id'], self.plan['signals'][s]['lane_id']):
                     s in unit['always_green'] for s in unit['signal_ids']}
            physical = unit['physical_junction_ids']
            for actor, transform, waypoint in observed:
                actor_id = actor.id
                key = (waypoint.road_id, waypoint.lane_id)
                if key in lanes:
                    tracked[actor_id] = not lanes[key]
                elif (waypoint.is_junction and waypoint.junction_id in physical and actor_id not in tracked):
                    tracked[actor_id] = True
                if not tracked.get(actor_id):
                    continue
                if waypoint.is_junction and waypoint.junction_id in physical:
                    at = waypoint
                else:
                    if actor_id not in footprint:
                        box = actor.bounding_box
                        points = [transform.transform(carla.Location(
                            x=box.location.x + sign * (box.extent.x + .5),
                            y=box.location.y, z=box.location.z)) for sign in (-1, 1)]
                        footprint[actor_id] = [road_map.get_waypoint(point) for point in points]
                    at = next((edge for edge in footprint[actor_id]
                               if edge and edge.is_junction and edge.junction_id in physical), None)
                if at is not None:
                    occupied.add(unit_id)
                    evidence.setdefault(unit_id, []).append(dict(
                        actor_id=actor_id, vehicle_id=actor.attributes.get('role_name'),
                        road_id=waypoint.road_id, lane_id=waypoint.lane_id, s=waypoint.s,
                        contact_road_id=at.road_id, speed_mps=actor.get_velocity().length()))
        self.clearance_evidence = evidence
        return occupied

    def apply(self, now):
        import carla
        occupied=self.occupied_units()
        def report(unit, stamp, started):
            reported = getattr(self, 'reported_clearance', set())
            identity = (unit['unit_id'], started)
            if identity not in reported:
                self.watchdog_log.event(stamp, 'clearance_watchdog_hold', unit_id=unit['unit_id'],
                                        held_s=stamp-started, actors=self.clearance_evidence.get(unit['unit_id'], []))
                reported.add(identity)
                self.reported_clearance = reported

        watchdog = report if getattr(self, 'watchdog_log', None) is not None else None
        states=self.schedule.at(now,lambda unit:unit['unit_id'] in occupied, watchdog)
        for color in ('Red','Yellow','Green'):
            for sid,state in states.items():
                if state==color and (self.expected is None or self.expected[sid]!=state):
                    self.lights[sid].set_state(getattr(carla.TrafficLightState,state))
        self.expected=states
        # set_state is asynchronous. Fence all writes before the runner's tick,
        # exactly as the upstream controllers do; never advance the world here.
        if getattr(self,'client',None) is not None:
            self.client.apply_batch_sync([],False)

    def observe(self,now,log=None,check_parameters=False):
        for sid,light in self.lights.items():
            state=str(light.get_state())
            if state!=self.expected[sid] or light.is_frozen():
                raise RuntimeError('network signal readback mismatch: {} at {:.3f}s expected={} actual={} frozen={}'.format(
                    sid,now,self.expected[sid],state,light.is_frozen()))
            if check_parameters and (light.get_green_time(),light.get_yellow_time(),light.get_red_time())!=(1e9,1e9,1e9):
                raise RuntimeError('network signal timing modified externally: '+sid)
            self.seen[sid].add(state)
            if self.previous.get(sid)!=state and log:
                log.event(now,'signal_state',signal_id=sid,state=state)
            self.previous[sid]=state

    def preflight_seconds(self):
        return max(u['nominal_cycle_s']+u['initial_all_red_s'] for u in self.plan['units'])+1

    def assert_cycled(self):
        for unit in self.plan['units']:
            for sid in unit['signal_ids']:
                required={s['states'][sid] for s in unit['stages']}
                if not required <= self.seen[sid]:raise RuntimeError('network phase not observed: '+sid)

    def vehicle_evidence(self, record, waypoint, location, speed, now, log):
        super().vehicle_evidence(record, waypoint, location, speed, now, log)
        from .gap_negotiation import next_green
        wait = record.get('signal_wait')
        if wait:
            wait['next_green'] = next_green(self.plan, wait['signal_id'], now)

    def restore(self):
        errors=[]
        for light,state,g,y,r in self.saved:
            try:
                light.set_green_time(g);light.set_yellow_time(y);light.set_red_time(r);light.set_state(state)
            except Exception as exc:errors.append(str(exc))
        if getattr(self,'client',None) is not None:
            try:self.client.apply_batch_sync([],False)
            except Exception as exc:errors.append(str(exc))
        if errors:raise RuntimeError('signal restore failures: '+str(errors))
