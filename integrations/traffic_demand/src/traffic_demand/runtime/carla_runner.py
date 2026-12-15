"""Single-tick-owner CARLA 0.9.15 runner for immutable P1 scenarios."""
import math
import os
import queue as thread_queue
import subprocess
import sys
import time
from collections import Counter
import xml.etree.ElementTree as ET
from pathlib import Path

from traffic_demand.demand.config import encoded, read_config
from .scenario import validate_scenario, demand_rows, file_hash
from .spawn_queue import SpawnQueue
from .vehicle_registry import RouteProgress
from .semantic_progress import SemanticProgress
from .driving_area import driving_sample
from .planned_lane_change import (
    _speed_commands, guard_sweeps, maintain_request, prepare_intents,
    request_lane_changes, set_speed, update_occupancy,
)
from .metrics import RunLog
from .signals import NativeSignals
from .telemetry import process_memory
from .frame_state import bounds, FrameState, SpeedCommands, observed, trace_sample


def xml_node(element):
    return (element.tag, sorted(element.attrib.items()), (element.text or '').strip(),
            [xml_node(child) for child in element])


def safe_spawn(transform, vehicles, clearance_m=8, reaction_s=1.5):
    for actor in vehicles:
        location = actor.get_location()
        distance = location.distance(transform.location)
        velocity = actor.get_velocity()
        dx, dy = transform.location.x-location.x, transform.location.y-location.y
        closing = max(0, (velocity.x*dx+velocity.y*dy)/max(distance, 0.01))
        if distance < clearance_m + closing * reaction_s:
            return False
    return True


def run(scenario, output, root, host='localhost', port=2000, tm_port=8000,
        drain_timeout_s=600, max_active=100, no_rendering=False, reuse_world=False,
        beautify='auto', fixed_delta_seconds=0.05, metrics_interval_s=1.0,
        target_speed_kmh=None, native_green_s=3.0, native_yellow_s=2.0, native_red_s=1.0,
        external_controller=None, signal_plan=None, route_enforcement='auto',
        coordination_mode='tm_only', lane_change_speed_reduction_pct=15.0,
        lane_task_execution=False):
    import carla
    dt = fixed_delta_seconds
    if (not math.isfinite(dt) or not 0 < dt <= 0.1 or
            not math.isfinite(drain_timeout_s) or drain_timeout_s < 0 or
            type(max_active) is not int or max_active < 1 or
            not math.isfinite(metrics_interval_s) or metrics_interval_s < dt or
            (target_speed_kmh is not None and (not math.isfinite(target_speed_kmh) or not 0 < target_speed_kmh <= 60))):
        raise ValueError('invalid runtime limits, step, metrics interval or target speed')
    if any(type(t) not in (float, int) or not math.isfinite(t) or not 0 < t <= 300
           for t in (native_green_s, native_yellow_s, native_red_s)):
        raise ValueError('native cycle values must be finite and in (0, 300] seconds')
    if not math.isfinite(lane_change_speed_reduction_pct) or not 10 <= lane_change_speed_reduction_pct <= 20:
        raise ValueError('lane change speed reduction must be 10 to 20 percent')
    data = validate_scenario(scenario, Path(root)/'maps/baselines')
    if route_enforcement not in ('auto', 'strict', 'observe'):
        raise ValueError('unsupported route enforcement policy')
    from .coordination import Coordinator, MODES
    if coordination_mode not in MODES:
        raise ValueError('unsupported coordination mode')
    coordinator = Coordinator(coordination_mode)
    coordination_enabled = coordination_mode != 'tm_only'
    if route_enforcement == 'auto':
        route_enforcement = ('observe' if data.get('config', {}).get('route_mode') == 'random_turns' else 'strict')
    route_deviation_vehicles = set()
    red_violation_vehicles = set()
    completion_routes = dict(original=0, rerouted=0)
    semantic_monitor = data.get('config', {}).get('route_mode') == 'random_turns'
    if external_controller is not None:
        if no_rendering:
            raise ValueError('external camera controller requires rendering')
        external_controller.validate(scenario, data)
    plan = None
    if signal_plan is not None:
        from .network_signals import NetworkSignals, validate_plan
        plan = read_config(signal_plan)
        validate_plan(plan, data['design'])
    required_plan = data['manifest'].get('required_signal_plan_sha256')
    if required_plan and (plan is None or plan['plan_sha256'] != required_plan):
        raise ValueError('pressure-based demand requires its bound --signal-plan; native or different timing is not comparable')
    from traffic_demand.demand.pressure import validate_controller_binding
    validate_controller_binding(data['manifest'], dict(kind='TM' if external_controller is None else 'external',
        target_speed_kmh=target_speed_kmh, distance_to_leading_vehicle_m=3., blueprint='vehicle.tesla.model3',
        auto_lane_change=semantic_monitor,
        route_monitor_policy=SemanticProgress.policy if semantic_monitor else 'frozen_geometry_v1'))
    log = RunLog(output)
    pending = SpawnQueue(demand_rows(scenario), data['routes'], dt)
    active, owned = {}, {}
    collisions = thread_queue.Queue()
    world = tm = saved_settings = signals = None
    now, tick, origin, last_frame = 0.0, 0, None, None
    fatal, cleanup_errors = None, []
    started = time.monotonic()
    run_started = started
    tick_wall = 0.0
    next_metric = 0.0
    performance = Counter()
    coordination_stats = Counter()
    signal_rows = None
    config = dict(schema_version='traffic_demand.run.1', scenario_manifest_sha256=file_hash(Path(scenario)/'manifest.json'),
        scenario=str(Path(scenario).resolve()), map_id=data['manifest']['map_id'], host=host, port=port,
        tm_port=tm_port, tm_seed=data['manifest']['seed'] % (2**31), tm_seed_rule='scenario seed modulo 2**31', fixed_delta_seconds=dt,
        substepping=True, max_substep_delta_time=0.01, max_substeps=10,
        no_rendering=no_rendering, reuse_world=reuse_world, beautify=beautify,
        drain_timeout_s=drain_timeout_s, max_active=max_active, resource_capacity=max_active,
        target_speed_kmh=target_speed_kmh, blueprint='vehicle.tesla.model3',
        auto_lane_change=data['config'].get('route_mode', 'catalog') == 'random_turns',
        ignore_lights_percentage=0, ignore_vehicles_percentage=0,
        spawn_clearance_m=8.0, spawn_reaction_s=1.5, distance_to_leading_vehicle_m=3.0,
        collision_sensor=True, rgb_lidar=False, metrics_interval_s=metrics_interval_s,
        exit_buffer_before_route_end_m=20.0,
        completion='cross explicit exit-lane plane 20m before frozen route end after full ordered road/lane traversal; two-frame collision grace')
    config['coordination_version'] = 'v10.3'
    config['lane_task_execution'] = bool(lane_task_execution)
    if lane_task_execution:
        config['stationary_actor_protection'] = 'brake_one_sync_frame_then_restore_tm'
    config['stagnation_replanning_enabled'] = False
    config['coordination_runtime'] = dict(gap_checks_hz=5, safety_hz=1/dt, trace_samples_per_vehicle=100,
        stabilization_s=.5, request_reservation_s=10, spatial_cell_m=40)
    config['coordination_mode'] = coordination_mode
    config['coordination_actuation_enabled'] = coordination_enabled
    config['baseline_contract'] = 'tm_only_no_custom_lane_change_or_sweep_v1'
    config['speed_policy'] = 'map_limit' if target_speed_kmh is None else 'explicit_kmh'
    if plan is not None:
        config['signal_control'] = dict(mode='network_plan', plan=plan, source=str(signal_plan), source_sha256=file_hash(signal_plan))
    config['route_enforcement'] = route_enforcement
    config['route_monitor_policy'] = SemanticProgress.policy if semantic_monitor else 'frozen_geometry_v1'
    if semantic_monitor:
        config['tm_route_guidance'] = 'ordered junction turn instructions, or waypoint paths for routes through a roundabout'
        config['lane_change_wait_timeout_s'] = 180
        config['lane_change_speed_reduction_pct'] = lane_change_speed_reduction_pct
        config['automatic_overtaking_policy'] = 'custom coordination disables unrelated overtaking; required legal changes remain enabled'
        config['completion'] = 'ordered roads/junctions and required lane changes in legal driving area, then specified exit plane; two-frame collision grace'
        config['driving_area_check'] = 'vehicle center within driving lane width + 0.15m, vertical error <=1.5m; not full vehicle footprint'
    config['runtime_sources_sha256'] = {p.name: file_hash(p) for p in Path(__file__).parent.glob('*.py')}
    if external_controller is not None:
        config['external_controller'] = external_controller.description()
        config['rgb_lidar'] = 'RGB on selected vehicle only; no lidar'
    (log.folder/'run_config.json').write_bytes(encoded(config))

    def destroy(actor):
        if actor is None or actor.id not in owned:
            return
        try:
            if actor.type_id.startswith('sensor.'):
                actor.stop()
            if actor.is_alive and not actor.destroy():
                raise RuntimeError('destroy returned false')
            owned.pop(actor.id, None)
        except Exception as exc:
            cleanup_errors.append('{}: {}'.format(actor.id, exc))

    def finish(actor_id, status, reason=None):
        record = active.pop(actor_id)
        if status == 'completed':
            completion_routes['rerouted' if record.get('replan_history') else 'original'] += 1
        _speed_commands.pop(id(record['actor']), None)
        destroy(record.get('rgb_sensor'))
        destroy(record.get('sensor'))
        destroy(record['actor'])
        log.trip(record['row'], status, now, detail=reason, actor_id=actor_id,
                 last_route_diagnostic=record['progress'].last_diagnostic,
                 rerouted=bool(record.get('replan_history')), replan_history=record.get('replan_history', []),
                 replan_attempts=record.get('replan_attempts', 0),
                 diversion=record.get('diversion'),
                 diversion_history=record.get('diversion_history', []),
                 red_violation_observed=bool(record.get('red_violation')),
                 last_lane_gap=record.get('last_lane_gap'),
                 control_owner=('external' if record.get('external_control') else
                                'protected_path' if record.get('protected_path') else
                                'pid' if task_runtime and actor_id in task_runtime.drivers else 'tm'),
                 lane_change_timeout_observed=bool(record.get('timeout_reported')),
                 protected_path_active=record.get('protected_path'),
                 last_lane_change_request=record.get('lane_change_request'),
                 last_lane_change_state=record.get('lane_change_state'),
                 control_trace=list(record.get('control_trace', [])) if status != 'completed' else [],
                 final_speed_command=record.get('final_speed_command'),
                 last_speed_command_s=record.get('last_speed_command_s'),
                 continuous_stopped_s=record.get('continuous_stopped_s', 0),
                 no_progress_s=record.get('no_progress_s', 0),
                 actual_depart_s=record['actual_depart_s'],
                 exit_s=record['crossed_tick']*dt if 'crossed_tick' in record and (task_runtime or status == 'completed') else None,
                 red_light_stops=sorted(record.get('red_stops', [])),
                 signal_crossings=record.get('crossings', []), **record['progress'].evidence())

    def tick_world():
        nonlocal last_frame, tick_wall
        before = time.monotonic()
        frame = world.tick(30)
        tick_wall = time.monotonic()-before
        if last_frame is not None and frame != last_frame + 1:
            raise RuntimeError('another client advanced simulation: frame discontinuity')
        last_frame = frame
        return frame

    task_runtime=None
    flow_observation = None
    camera_clip = None
    camera_requested = os.environ.get('TRAFFIC_RERUN_CAMERA')
    try:
        if external_controller is not None:
            external_controller.start(log.folder)
        client = carla.Client(host, port)
        client.set_timeout(120)
        print('Connecting to CARLA {}:{}'.format(host, port), flush=True)
        config['server_version'] = client.get_server_version()
        if not (config['server_version'].startswith('0.9.15') or config['server_version'] == '1.0'):
            raise RuntimeError('requires CARLA 0.9.15 or 1.0')
        existing = client.get_world()
        if existing.get_settings().synchronous_mode:
            raise RuntimeError('world is already synchronous; another run may own ticks')
        existing.wait_for_tick(15)
        if any(existing.get_actors().filter(pattern) for pattern in ('vehicle.*', 'sensor.*', 'walker.*')):
            raise RuntimeError('world has active vehicles/sensors/walkers; cannot take ownership')
        if not reuse_world:
            print('Loading frozen map: ' + data['manifest']['map_id'], flush=True)
            loader_log = log.folder/'map_loader.log'
            with loader_log.open('w', encoding='utf-8') as stream:
                result = subprocess.run([sys.executable, '-u', '-B', str(Path(root)/'tools/load_map.py'),
                                        str(data['map_dir']), str(port), host], stdout=stream, stderr=subprocess.STDOUT)
            if result.returncode:
                detail = loader_log.read_text(encoding='utf-8', errors='replace')[-6000:]
                raise RuntimeError('map loader exited {}; log: {}\n{}'.format(result.returncode, loader_log, detail))
            print(loader_log.read_text(encoding='utf-8', errors='replace'), flush=True)
        world = client.get_world()
        print('Checking loaded OpenDRIVE against frozen scenario', flush=True)
        if xml_node(ET.fromstring(world.get_map().to_opendrive())) != xml_node(ET.fromstring(data['raw'])):
            raise RuntimeError('live OpenDRIVE content does not match frozen scenario')
        saved_settings = world.get_settings()
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = dt
        settings.substepping = True
        settings.max_substep_delta_time = 0.01
        settings.max_substeps = 10
        settings.no_rendering_mode = no_rendering
        world.apply_settings(settings)
        tm = client.get_trafficmanager(tm_port)
        tm.set_synchronous_mode(True)
        tm.set_random_device_seed(config['tm_seed'])
        tm.set_global_distance_to_leading_vehicle(3.0)
        tick_world()
        stop_lines = read_config(data['map_dir']/'safety_rules.json')['stop_lines']
        if plan is None:
            signals = NativeSignals(world, data['design'], stop_lines)
            config['native_signals_before_cycle_configuration'] = signals.rows
            for light in signals.lights.values():
                light.set_green_time(native_green_s)
                light.set_yellow_time(native_yellow_s)
                light.set_red_time(native_red_s)
            tick_world()
            signals = NativeSignals(world, data['design'], stop_lines)
        else:
            signals = NetworkSignals(world, data['design'], stop_lines, plan, client=client)
            config['native_signals_before_cycle_configuration'] = signals.rows
            signals.start()
        config['stop_line_monitoring'] = list(signals.stops.values())
        config['native_cycle_configuration'] = dict(green_s=native_green_s, yellow_s=native_yellow_s,
            red_s=native_red_s, reason='explicit native CARLA cycle parameters; no custom phase controller')
        if plan is not None:
            config['native_cycle_configuration'] = dict(reason='replaced by explicit network signal plan; see signal_control')
        (log.folder/'run_config.json').write_bytes(encoded(config))
        signal_rows = signals.rows
        if plan is None:
            world.reset_all_traffic_lights()
        preflight_s = signals.preflight_seconds()
        print('Checking native signal cycles: {:.1f} simulation seconds'.format(preflight_s), flush=True)
        for index in range(math.ceil(preflight_s/dt)):
            if plan is not None:
                signals.apply(index*dt)
            tick_world()
            signals.observe(index*dt, check_parameters=index % max(1, round(1/dt)) == 0)
        signals.assert_cycled()
        config['signal_preflight'] = dict(passed=True, observed_s=preflight_s,
            observed_states={s: sorted(states) for s, states in signals.seen.items()}, native_signals=signal_rows)
        if plan is None:
            world.reset_all_traffic_lights()
        else:
            signals.reset()
            signals.apply(0.0)
        tick_world()
        for sid, light in signals.lights.items():
            signal_rows[sid]['scenario_initial_state'] = str(light.get_state())
            signal_rows[sid]['scenario_initial_elapsed_s'] = light.get_elapsed_time()
        origin = world.get_snapshot().timestamp.elapsed_seconds
        config['scene_origin_server_elapsed_s'] = origin
        config['scene_origin_frame'] = last_frame
        config['load_report'] = str(data['map_dir']/'load_report.json')
        report_path = data['map_dir']/'load_report.json'
        if report_path.exists():
            config['load_report_sha256'] = file_hash(report_path)
        (log.folder/'run_config.json').write_bytes(encoded(config))
        road_map = world.get_map()
        junction_by_road = {}
        for route in data['routes'].values():
            for point in route['route']:
                if point['road_id'] not in junction_by_road:
                    waypoint = road_map.get_waypoint_xodr(point['road_id'], point['lane_id'], point['s'])
                    junction_by_road[point['road_id']] = waypoint.junction_id if waypoint.is_junction else None
        recovery_planner = None
        junction_admission = None
        if coordination_mode == 'tm_with_recovery' and semantic_monitor:
            from ..route_adapter.route_topology import LaneGraph
            from .dynamic_recovery import RecoveryPlanner, evacuate, recover
            recovery_graph = LaneGraph(road_map)
            design = data['design']
            recovery_planner = RecoveryPlanner.for_design(recovery_graph, design)
            for first, last in recovery_graph.segments.values():
                junction_by_road[first.road_id] = first.junction_id if first.is_junction else None
        if lane_task_execution:
            if not coordination_enabled or not semantic_monitor or plan is None:
                raise ValueError('lane task execution requires semantic coordination and explicit signal plan')
            from agents.navigation.controller import VehiclePIDController
            from .lane_task_runtime import LaneTaskRuntime, TM_IDLE_PROTECTION_S, TM_IDLE_SPEED_MPS
            from .lane_task_path import CHANGE_LENGTH_M, CHANGE_TAIL_M
            task_runtime=LaneTaskRuntime(tm,world,active,signals,carla,tm_port,log,VehiclePIDController,target_speed_kmh)
            from .protected_paths import ProtectedPaths
            from .forward_safety import forward_limit
            task_runtime.protected = ProtectedPaths(task_runtime, data['design'])
            if recovery_planner is not None:
                from .junction_admission import JunctionAdmission
                junction_admission = JunctionAdmission(recovery_graph, signals, task_runtime.protected.ring_junctions)
                task_runtime.protected.junction_admission = junction_admission
                log.event(0., 'junction_admission_initialized', movements=len(junction_admission.movements))
            if data['design']['config'].get('type') == 'heterogeneous':
                signals.watchdog_log = log
        bp = world.get_blueprint_library().find(config['blueprint'])
        if task_runtime is not None and bp.has_attribute('sticky_control'):
            # CARLA's cached manual command can outlive a period of TM control.
            # Resend identical commands after an autopilot handoff.
            bp.set_attribute('sticky_control', 'false')
        from .flow_observation import FlowObservation
        raw_checkpoint = os.environ.get('TRAFFIC_DRAIN_CHECKPOINT_S')
        flow_observation = FlowObservation(signals, road_map, plan, data['design'], log,
                                           metrics_interval_s, float(raw_checkpoint) if raw_checkpoint else None)
        next_flow_sample = 0.
        sensor_bp = world.get_blueprint_library().find('sensor.other.collision')
        run_started = time.monotonic()
        deadline = data['end_s'] + drain_timeout_s
        print('Running {} trips; demand end {:.1f}s, drain deadline {:.1f}s'.format(data['total'], data['end_s'], deadline), flush=True)
        while True:
            # Scene-relative integer ticks avoid accumulated floating point clock drift.
            now = tick * dt
            snapshot = world.get_snapshot()
            actual_elapsed = snapshot.timestamp.elapsed_seconds-origin
            frame_started = time.monotonic()
            if abs(actual_elapsed-now) > max(0.002, dt*0.1):
                raise RuntimeError('world simulation clock changed unexpectedly')
            pending.advance(now)
            while not collisions.empty():
                actor_id, frame, other_id, impulse = collisions.get_nowait()
                if actor_id in active:
                    impact = []
                    for participant in (actor_id, other_id):
                        sample = snapshot.find(participant)
                        current = active.get(participant, {})
                        evidence = dict(actor_id=participant, vehicle_id=current.get('row', {}).get('vehicle_id'),
                                    prior_lane=current.get('last_lane'), protected_path=current.get('protected_path'))
                        if sample is not None:
                            transform = sample.get_transform()
                            pos = transform.location
                            evidence.update(position=[pos.x, pos.y, pos.z], yaw_deg=transform.rotation.yaw,
                                            speed_mps=sample.get_velocity().length())
                            box = current.get('bounding_box')
                            if box is not None:
                                offset = box.location
                                center = transform.transform(carla.Location(x=offset.x, y=offset.y, z=offset.z))
                                evidence['vehicle_box'] = dict(center=[center.x, center.y, center.z],
                                                               extent=[box.extent.x, box.extent.y, box.extent.z])
                        impact.append(evidence)
                    log.event(now, 'collision', actor_id=actor_id, frame=frame, other_actor_id=other_id,
                              impulse=impulse, observed_frame=snapshot.frame, participants=impact)
                    finish(actor_id, 'collision', 'collision sensor event')
            # Remove dead actors before any neighbor arbitration reads them.
            for actor_id, record in list(active.items()):
                if not record['actor'].is_alive:
                    finish(actor_id, 'actor_disappeared', 'actor vanished before terminal plane')
            phase_started = time.monotonic()
            frame = FrameState(active, snapshot)
            commands = SpeedCommands(task_runtime or tm, active, target_speed_kmh,
                                     protect_waiting_at_red=task_runtime is not None and plan is not None)
            performance['observation_s'] += time.monotonic()-phase_started
            phase_started = time.monotonic()
            for actor_id, record in list(active.items()):
                actor = record['actor']
                if not actor.is_alive:
                    finish(actor_id, 'actor_disappeared', 'actor vanished before terminal plane')
                    continue
                location = observed(record, 'location')
                velocity = observed(record, 'velocity')
                speed = math.sqrt(velocity.x**2+velocity.y**2+velocity.z**2)
                semantic_args = {}
                if semantic_monitor:
                    waypoint, on_road, change_allowed = driving_sample(road_map, location, record.get('previous_waypoint'), carla)
                    semantic_args = dict(driving_area=on_road, lane_change_allowed=change_allowed)
                    if on_road:
                        record['previous_waypoint'] = waypoint
                else:
                    waypoint = road_map.get_waypoint(location, project_to_road=False, lane_type=carla.LaneType.Driving)
                actual_lane = (waypoint.road_id, waypoint.lane_id) if waypoint else None
                if waypoint is not None and waypoint.is_junction:
                    record['junction_exit_until'] = now + 1.0
                record['last_speed_mps'] = speed
                # Recovery mode observes only local vehicle state here; CARLA
                # movement occupancy remains owned by the signal controller.
                record['last_lane'] = actual_lane
                crossed, invalid = record['progress'].update(location.x, location.y, location.z, actual_lane,
                    max_step_m=max(8, speed*dt+3), yaw=observed(record, 'transform').rotation.yaw,
                    projected_junction=waypoint.junction_id if waypoint is not None and waypoint.is_junction else None,
                    **semantic_args)
                diagnostic = record['progress'].last_diagnostic
                record['frame_waypoint'] = waypoint
                record['frame_invalid'] = invalid
                record.pop('boundary_speed_cap', None)
                diagnostic_mode = (diagnostic['projection_corrected'], diagnostic['bad'])
                if diagnostic_mode != record.get('diagnostic_mode', (False, False)):
                    log.event(now, 'route_monitor_state', vehicle_id=record['row']['vehicle_id'],
                              route_id=record['row']['route_id'], **diagnostic)
                record['diagnostic_mode'] = diagnostic_mode
                signals.vehicle_evidence(record, waypoint, location, speed, now, log)
                if record.get('red_violation'):
                    red_violation_vehicles.add(record['row']['vehicle_id'])
                if invalid and route_enforcement == 'observe':
                    vehicle_id = record['row']['vehicle_id']
                    if vehicle_id not in route_deviation_vehicles:
                        route_deviation_vehicles.add(vehicle_id)
                        log.event(now, 'route_deviation_observed', vehicle_id=vehicle_id,
                                  route_id=record['row']['route_id'], action='continue_driving',
                                  diagnostic=diagnostic)
                early_exit = False
                if task_runtime and recovery_planner is not None and waypoint is not None and not crossed:
                    boundary_room = recovery_planner.unverified_boundary_room(waypoint, record['progress'])
                    if boundary_room is not None and boundary_room <= 60.:
                        # The TM waypoint buffer can reach the endpoint about 20 m ahead.
                        record['boundary_speed_cap'] = math.sqrt(4. * max(0., boundary_room - 30.)) * 3.6
                        if (actor_id not in task_runtime.drivers and not record.get('sweep_occupancy')
                                and not record.get('protected_path') and not record.get('external_control')
                                and 'crossed_tick' not in record):
                            lane_key = (waypoint.road_id, waypoint.lane_id)
                            if record.get('boundary_recovery_lane') != lane_key:
                                record['boundary_recovery_lane'] = lane_key
                                if evacuate(record, waypoint, recovery_planner, commands, now, log,
                                            carla, junction_by_road, 'boundary_lane_mismatch'):
                                    record.pop('boundary_speed_cap', None)
                                    recovered = True
                if (task_runtime and recovery_planner is not None and waypoint is not None
                        and not waypoint.is_junction and actor_id not in task_runtime.drivers
                        and not record.get('sweep_occupancy') and not record.get('replan_history')
                        and not invalid and route_enforcement == 'observe'):
                    progress = record['progress']
                    window = record.get('lane_window')
                    state = record.get('lane_change_state')
                    index = progress.stage_index
                    prior = record.get('early_exit_attempt')
                    retry = (prior is None or prior[0] != index or
                             (prior[2] == 1 and prior[1] != waypoint.lane_id))
                    early_exit = (
                        index >= 0 and window and state and state[0] == index
                        and record.get('lane_window_key') == (index, waypoint.road_id, waypoint.lane_id)
                        and progress.stages[index]['key'] == ('road', waypoint.road_id)
                        and progress.stages[index]['lanes'][-1] != waypoint.lane_id
                        and retry
                        and state[-1] in ('target_lane_gap', 'source_lane_gap',
                                          'rear_braking_risk', 'target_gap_reserved',
                                          'yielding_right_priority', 'path_unavailable')
                        and window['legal_distance_m'] <=
                        max(45, window['required_distance_estimate_m']) + 40)
                recovered = False
                if ((invalid or early_exit) and route_enforcement == 'observe' and recovery_planner is not None
                        and not (task_runtime and actor_id in task_runtime.drivers)
                        and not (external_controller is not None and
                                 record['row']['vehicle_id'] == external_controller.vehicle_id)):
                    if early_exit:
                        attempts = prior[2] + 1 if prior and prior[0] == index else 1
                        record['early_exit_attempt'] = (index, waypoint.lane_id, attempts)
                    if not record.get('diversion'):
                        recovered = recover(record, waypoint, recovery_planner, commands, now, log,
                                            carla, junction_by_road, early=early_exit)
                    if recovered:
                        set_speed(commands, actor, target_speed_kmh)
                if (task_runtime and not record.get('external_control')
                        and record.get('no_progress_s', 0) >= 60
                        and not record.get('long_stop_reported')):
                    record['long_stop_reported'] = True
                    lead = None
                    if waypoint is not None:
                        forward = waypoint.transform.get_forward_vector()
                        for other in frame.neighbors(record, 45):
                            if other is record or other.get('last_lane') != actual_lane:
                                continue
                            pos = observed(other, 'location')
                            along = (pos.x-location.x)*forward.x + (pos.y-location.y)*forward.y
                            if along > 0 and abs(pos.z-location.z) <= 2 and (lead is None or along < lead['distance_m']):
                                lead = dict(distance_m=along, vehicle_id=other['row']['vehicle_id'],
                                            command=other.get('final_speed_command'))
                    control = actor.get_control()
                    log.event(now, 'long_stop_control_evidence', vehicle_id=record['row']['vehicle_id'],
                              lane=actual_lane, lead=lead, signal=record.get('signal_wait'),
                              throttle=control.throttle, brake=control.brake, reverse=control.reverse,
                              command=record.get('final_speed_command'),
                              command_submitted_s=record.get('last_speed_command_s'),
                              control_owner='pid' if actor_id in task_runtime.drivers else 'tm')
                if task_runtime and record.get('lane_change_timeout') and not record.get('timeout_reported'):
                    record['timeout_reported'] = True
                    previous = record.get('lane_change_state')
                    neighbors = {}
                    if waypoint and previous and previous[0] == record['progress'].stage_index:
                        forward = waypoint.transform.get_forward_vector()
                        target = (waypoint.road_id, previous[1])
                        for other in frame.neighbors(record, 45):
                            if other is record or other.get('last_lane') != target:
                                continue
                            pos = observed(other, 'location')
                            if abs(pos.z-location.z) > 2:
                                continue
                            along = (pos.x-location.x)*forward.x + (pos.y-location.y)*forward.y
                            side = 'front' if along >= 0 else 'rear'
                            gap = abs(along)-bounds(record).extent.x-bounds(other).extent.x
                            if side not in neighbors or gap < neighbors[side]['gap_m']:
                                speed_other = observed(other, 'velocity')
                                relative_speed = ((velocity.x-speed_other.x)*forward.x
                                                  +(velocity.y-speed_other.y)*forward.y)
                                neighbors[side] = dict(gap_m=gap, closing_speed_mps=relative_speed if along >= 0 else -relative_speed,
                                                       vehicle_id=other['row']['vehicle_id'])
                    log.event(now, 'lane_change_timeout_retained',
                              vehicle_id=record['row']['vehicle_id'], lane=actual_lane,
                              state=previous, gap=record.get('last_lane_gap'), target_neighbors=neighbors,
                              command=record.get('final_speed_command'),
                              command_submitted_s=record.get('last_speed_command_s'),
                              tm_auto_lane_change=False,
                              control_owner='pid' if actor_id in task_runtime.drivers else 'tm')
                if (task_runtime and recovery_planner is not None and waypoint is not None
                        and not waypoint.is_junction and semantic_args.get('driving_area')
                        and actor_id not in task_runtime.drivers
                        and not record.get('protected_path')
                        and not record.get('sweep_occupancy') and not record.get('external_control')
                        and 'crossed_tick' not in record and not crossed and not recovered):
                    window = record.get('lane_window') or {}
                    lane = (waypoint.road_id, waypoint.section_id, waypoint.lane_id)
                    stage = record['progress'].stage_index
                    short_window = (
                        record.get('lane_window_key') == (stage, lane[0], lane[2])
                        and window.get('legal_distance_m', 100) <= 30
                        and window['legal_distance_m'] < window['required_distance_estimate_m'])
                    held_at_end = record.get('speed_reason') == 'road_end_hold'
                    wait_started = record.get('lane_change_wait_started', now)
                    no_execution_room = False
                    progress = record['progress']
                    if (record.get('lane_change_waiting') and now - wait_started >= 10 and stage >= 0
                            and progress.stages[stage]['key'] == ('road', lane[0])):
                        end_station = progress.points[progress.stages[stage]['last']]['s']
                        no_execution_room = abs(end_station - waypoint.s) < CHANGE_LENGTH_M + CHANGE_TAIL_M
                    blocked = ((short_window or held_at_end) and record.get('lane_change_waiting')
                               and record.get('no_progress_s', 0) >= 45)
                    timeout = record.get('lane_change_timeout')
                    attempted = record.get('exit_search_lanes', ())
                    diversion = record.get('diversion')
                    trigger = None
                    taper_blocked = (not invalid and record.get('lane_change_waiting')
                                     and recovery_planner.missed_taper_window(waypoint, progress, speed))
                    if diversion is None:
                        if invalid:
                            trigger = 'route_deviation'
                        elif taper_blocked:
                            trigger = 'taper_execution_window'
                        elif timeout:
                            trigger = 'wait_timeout'
                        elif no_execution_room:
                            trigger = 'insufficient_execution_room'
                        elif blocked:
                            trigger = 'blocked_window'
                    elif invalid and tuple(diversion['source_lane']) != lane:
                        # Rebase only after the vehicle is stably driving in the
                        # observed lane direction. Keep the previous violation.
                        heading_error = (diagnostic['yaw'] - waypoint.transform.rotation.yaw + 180) % 360 - 180
                        aligned = abs(heading_error) < 15
                        retries = len(record.get('diversion_history', ()))
                        if aligned and record.get('lateral_stable') and (
                                retries < 2 or lane in recovery_planner.exits):
                            trigger = 'diversion_route_deviation'
                    if trigger is not None and lane not in attempted:
                        record.setdefault('exit_search_lanes', set()).add(lane)
                        if evacuate(record, waypoint, recovery_planner, commands, now, log,
                                    carla, junction_by_road, trigger):
                            set_speed(commands, actor, target_speed_kmh)
                if record.get('lane_change_timeout') and not task_runtime:
                    finish(actor_id, 'lane_change_timeout', 'required lane change blocked for 180 simulation seconds')
                elif record.get('red_violation') and not task_runtime:
                    finish(actor_id, 'signal_violation', 'front crossed native stop plane on red')
                elif invalid and route_enforcement == 'strict':
                    finish(actor_id, 'route_failure', 'persistent corridor/lane/order mismatch')
                elif crossed and 'crossed_tick' not in record:
                    record['crossed_tick'] = tick
                    actor.set_autopilot(False, tm_port)
                    actor.apply_control(carla.VehicleControl(brake=1.0))
                    log.event(now, 'exit_plane_crossed', vehicle_id=record['row']['vehicle_id'], actor_id=actor_id)
                elif 'crossed_tick' in record and tick >= record['crossed_tick']+2:
                    if record.get('red_violation'):
                        finish(actor_id, 'signal_violation', 'red-light violation followed by verified exit')
                    else:
                        finish(actor_id, 'diverted_exit' if record.get('diversion') else 'completed')
            performance['monitor_s'] += time.monotonic()-phase_started
            phase_started = time.monotonic()
            if coordination_enabled and semantic_monitor:
                controlled = {aid: r for aid, r in active.items()
                              if 'crossed_tick' not in r and not r.get('external_control') and not r.get('protected_path')}
                # Populate occupancy for ALL vehicles before making the first decision.
                for record in controlled.values():
                    maintain_request(record, record.get('frame_waypoint'), commands, now,
                                     target_speed_kmh, log, invalid=record.get('frame_invalid', False))
                    update_occupancy(record, record.get('frame_waypoint'), now)
                if task_runtime:
                    task_runtime.restore_stationary_actors(now)
                    task_runtime.prepare(now)
                prepare_intents(controlled, now)
                from .gap_negotiation import arrange_gaps
                arrange_gaps(frame, now, signals, carla, log)
                request_lane_changes(controlled.values(), frame, commands, now, target_speed_kmh,
                                     log, carla, lane_change_speed_reduction_pct)
                performance['planning_s'] += time.monotonic()-phase_started
                phase_started = time.monotonic()
                commands.temporary = True
                guard_sweeps(frame, commands, now, target_speed_kmh, log)
                commands.temporary = False
                performance['guards_s'] += time.monotonic()-phase_started
            phase_started = time.monotonic()
            if task_runtime:
                if junction_admission is not None:
                    junction_admission.update(active, now, log)
                for record in active.values():
                    if 'crossed_tick' not in record and not record.get('external_control'):
                        record['forward_safety'] = forward_limit(record, frame, junction_admission)
            commands.commit(now)
            if task_runtime:
                task_runtime.advance(now, frame)
                if task_runtime.protected is not None:
                    task_runtime.protected.advance(now, frame, active)
            coordination_stats.update(commands.stats)
            performance['command_s'] += time.monotonic()-phase_started
            for record in active.values():
                trace_sample(record, now, log)
                if task_runtime:
                    if record['last_speed_mps'] >= TM_IDLE_SPEED_MPS:
                        record.pop('tm_idle_since_s', None)
                    elif now-record.setdefault('tm_idle_since_s', now) >= TM_IDLE_PROTECTION_S:
                        task_runtime.protect_stationary_actor(record, now)
            if coordination_mode == 'tm_with_recovery' and tick % max(1, round(1/dt)) == 0:
                result = coordinator.observe(now, {r['row']['vehicle_id']: {'speed_mps': r.get('last_speed_mps', 0)}
                                                   for r in active.values()}, {})
                coordination_stats['stagnation_events'] += len(result.get('new_stalled', []))
            performance['frames'] += 1
            signals.observe(now, log, check_parameters=tick % max(1, round(1/dt)) == 0)
            if now >= next_flow_sample:
                flow_observation.sample(now, active, pending)
                next_flow_sample += metrics_interval_s
            if now >= deadline:
                break
            vehicles = [r['actor'] for r in active.values()]
            for lane, row in pending.heads():
                if row['eligible_s'] > now:
                    continue
                reason = None
                if len(active) >= max_active:
                    reason = 'resource_capacity'
                    log.resource_limited = True
                route = data['routes'][row['route_id']]
                start = route['route'][0]
                waypoint = road_map.get_waypoint_xodr(start['road_id'], start['lane_id'], start['s'])
                transform = waypoint.transform
                transform.location.z += 0.3
                if reason is None and not safe_spawn(transform, vehicles):
                    reason = 'spawn_clearance'
                actor = None
                if reason is None:
                    bp.set_attribute('role_name', 'traffic_demand:' + row['vehicle_id'])
                    bp.set_attribute('color', '40,100,180')
                    actor = world.try_spawn_actor(bp, transform)
                    if actor is None:
                        reason = 'spawn_rejected'
                if actor is None:
                    if reason != row['wait_reason']:
                        row['wait_reason'] = reason
                        log.event(now, 'waiting', vehicle_id=row['vehicle_id'], reason=reason)
                    continue
                owned[actor.id] = actor
                row = pending.pop(lane)
                record = dict(actor=actor, row=row, actual_depart_s=now,
                    route_movements=route.get('movements',[]),
                    progress=(SemanticProgress if semantic_monitor else RouteProgress)(
                        route['route'], exit_buffer_m=20.0, junction_by_road=junction_by_road))
                active[actor.id] = record
                log.spawned += 1
                vehicles.append(actor)
                sensor = world.spawn_actor(sensor_bp, carla.Transform(), attach_to=actor)
                owned[sensor.id] = sensor
                record['sensor'] = sensor
                sensor.listen(lambda event, aid=actor.id: collisions.put((aid, event.frame, event.other_actor.id,
                    math.sqrt(event.normal_impulse.x**2+event.normal_impulse.y**2+event.normal_impulse.z**2))))
                selected = external_controller is not None and row['vehicle_id'] == external_controller.vehicle_id
                record['external_control'] = selected
                if selected:
                    actor.set_autopilot(False, tm_port)
                    actor.apply_control(carla.VehicleControl(brake=1.0))
                    external_controller.attach(world, record, owned, last_frame)
                    log.event(now, 'external_control_attached', vehicle_id=row['vehicle_id'], actor_id=actor.id)
                else:
                    actor.set_autopilot(True, tm_port)
                    tm.auto_lane_change(actor, config['auto_lane_change'] and not coordination_enabled)
                    tm.random_left_lanechange_percentage(actor, 0)
                    tm.random_right_lanechange_percentage(actor, 0)
                    tm.ignore_lights_percentage(actor, 0)
                    tm.ignore_vehicles_percentage(actor, 0)
                    set_speed(tm, actor, target_speed_kmh)
                points = route['route']
                sampled = [p for i, p in enumerate(points) if i % 3 == 0 or i == len(points)-1 or
                           (i and p['road_id'] != points[i-1]['road_id'])]
                path = [carla.Location(x=p['x'], y=p['y'], z=p['z']) for p in sampled]
                # Keep a terminal same-lane guard point while the runner detects crossing.
                last = points[-1]
                terminal = road_map.get_waypoint_xodr(last['road_id'], last['lane_id'], last['s'])
                following = terminal.next(5.0)
                if len(following) != 1 or (following[0].road_id, following[0].lane_id) != (last['road_id'], last['lane_id']):
                    raise RuntimeError('terminal guard point leaves the frozen exit lane')
                path.append(following[0].transform.location)
                if not selected:
                    turns = [m['movement'] for m in route.get('movements', [])]
                    if semantic_monitor and 'roundabout' not in turns:
                        tm.set_route(actor, [turn.capitalize() for turn in turns])
                    else:
                        tm.set_path(actor, path)
                log.event(now, 'spawned', vehicle_id=row['vehicle_id'], actor_id=actor.id,
                          route_id=row['route_id'], planned_depart_s=row['depart_s'],
                          quantization_delay_s=row['eligible_s']-row['depart_s'], insertion_wait_s=now-row['eligible_s'])
            if now >= next_metric:
                stopped = Counter()
                for record in active.values():
                    if record.get('last_speed_mps', 0) < 0.5:
                        lane = record.get('last_lane')
                        if lane is not None:
                            stopped['{}:{}'.format(*lane)] += 1
                speeds = [r.get('last_speed_mps', 0) for r in active.values()]
                network = dict(stopped_speed_threshold_mps=0.5,
                    stopped=sum(s < 0.5 for s in speeds), stopped_by_lane=dict(stopped),
                    mean_speed_mps=sum(speeds)/len(speeds) if speeds else None,
                    owned_actor_count=len(owned), collision_callback_backlog=collisions.qsize(),
                    route_diagnostic_samples=sum(len(r['progress'].recent_diagnostics) for r in active.values()),
                    runner_memory=process_memory(), performance=dict(performance),
                    coordination=dict(mode=coordination_mode, stats=dict(coordination_stats),
                                      recoveries=coordinator.monitor.recoveries))
                log.metric(now, pending, len(active), time.monotonic()-run_started, tick_wall, network=network)
                next_metric += metrics_interval_s
            if pending.next is None and not pending.waiting and not active:
                break
            if external_controller is not None:
                for record in active.values():
                    if record['row']['vehicle_id'] == external_controller.vehicle_id and 'crossed_tick' not in record:
                        external_controller.step(world, record, last_frame, tick, now)
            if camera_requested and 175 <= now < 175 + dt:
                from .camera_clip import CameraClip
                camera_clip = CameraClip(world, carla, Path(os.environ['TRAFFIC_RERUN_ENCODER']),
                                         camera_requested, carla.Location(x=500,y=-500,z=125))
            if camera_clip is not None and camera_clip.sensor is not None and camera_clip.done:
                camera_clip.close()
            if plan is not None:
                signals.apply((tick+1)*dt)
            performance['python_frame_s'] += time.monotonic()-frame_started
            tick_world()
            performance['server_tick_s'] += tick_wall
            tick += 1
    except (Exception, KeyboardInterrupt) as exc:
        fatal = '{}: {}'.format(type(exc).__name__, exc)
        import traceback
        log.event(now, 'run_error', reason=fatal, traceback=traceback.format_exc())
    finally:
        if camera_clip is not None and camera_clip.sensor is not None:
            try:
                camera_clip.close()
            except Exception as exc:
                cleanup_errors.append('camera: '+str(exc))
        for actor_id in list(active):
            finish(actor_id, 'run_error_active' if fatal else 'drain_timeout_active', fatal or 'drain deadline reached')
        for lane in list(pending.queues):
            while lane in pending.queues:
                row = pending.pop(lane)
                log.trip(row, 'run_error_waiting' if fatal else 'drain_timeout_waiting', now,
                         detail=fatal or 'drain deadline reached', actor_id=None)
        for row in pending.remaining_future():
            log.trip(row, 'run_error_not_due', now, detail=fatal or 'run stopped before due time', due=False, actor_id=None)
        for actor in list(owned.values()):
            destroy(actor)
        if external_controller is not None:
            try:
                external_controller.close()
            except Exception as exc:
                cleanup_errors.append('external controller: ' + str(exc))
        if plan is not None and signals is not None:
            try:
                signals.restore()
            except Exception as exc:
                cleanup_errors.append('restore signals: '+str(exc))
        try:
            if tm is not None:
                tm.set_synchronous_mode(False)
            if saved_settings is not None:
                world.apply_settings(saved_settings)
        except Exception as exc:
            cleanup_errors.append('restore settings: ' + str(exc))
        try:
            log.metric(now, pending, 0, time.monotonic()-run_started, tick_wall)
        except Exception as exc:
            fatal = fatal or 'final metrics: ' + str(exc)
        if flow_observation is not None:
            try:
                flow_observation.publish()
            except Exception as exc:
                cleanup_errors.append('flow observations: ' + str(exc))
        summary = dict(schema_version='traffic_demand.run_summary.1', planned_total=data['total'],
            route_enforcement=route_enforcement,
            route_deviation_vehicle_count=len(route_deviation_vehicles),
            red_light_violation_vehicle_count=len(red_violation_vehicles),
            completion_routes=completion_routes, performance=dict(performance),
            coordination_stats=dict(coordination_stats),
            spawned=log.spawned, statuses=dict(log.status), by_route=log.routes, fatal_error=fatal,
            sim_s=now, wall_s=time.monotonic()-started, execution_wall_s=time.monotonic()-run_started,
            conservation_ok=pending.due == log.terminal_due,
            all_planned_accounted=sum(log.status.values()) == data['total'],
            resource_limited=log.resource_limited, peak_active=log.peak_active, peak_waiting=log.peak_waiting,
            cleanup_errors=cleanup_errors, owned_actor_ids_remaining=sorted(owned),
            native_signal_preflight_passed=config.get('signal_preflight', {}).get('passed', False),
            no_rendering=no_rendering, passed=(not fatal and not cleanup_errors and not owned
                and log.status['completed'] == data['total'] and not log.resource_limited))
        # Serialize before opening a file: serialization failures must never
        # leave a zero-byte summary masquerading as finalized evidence.
        try:
            print('Finalizing summary: serialize', flush=True)
            payload = encoded(summary)
            with (log.folder/'summary.json.tmp').open('xb') as handle:
                handle.write(payload)
                handle.flush()
                print('Finalizing summary: flush to disk', flush=True)
                os.fsync(handle.fileno())
            print('Finalizing summary: publish', flush=True)
            os.replace(str(log.folder/'summary.json.tmp'), str(log.folder/'summary.json'))
        finally:
            log.close()
    print('Run finished: ' + str(log.folder/'summary.json'), flush=True)
    return summary
