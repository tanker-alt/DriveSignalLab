"""Freeze candidate pressure demand and report sampling drift, never certify capacity."""
from collections import Counter
from .config import catalogs, digest, resolve, template
from .capacity import estimate


def validate_controller_binding(manifest, actual):
    required = manifest.get('required_controller')
    if required is not None and required != actual:
        raise ValueError('pressure demand requires its bound TM controller, speed, gap and route monitor')


def empirical_distribution(entries, routes, rows, fallback=None):
    ec, rc = Counter(), Counter()
    for row in rows:
        ec[row['entry_id']] += 1
        rc[row['route_id']] += 1
    if not sum(ec.values()):
        raise ValueError('empty source demand has no empirical capacity distribution')
    weights = {}
    for entry in entries:
        eid = entry['entry_id']
        for rid in entry['route_ids']:
            # Conditional probabilities of a zero-weight entry do not affect
            # load, but must remain defined for the capacity contract.
            weights[rid] = rc[rid] if ec[eid] else (fallback[eid][rid] if fallback else 1)
    return dict(entry_weights={e['entry_id']: ec[e['entry_id']] for e in entries}, route_weights=weights)


def pressure_config(adapter, reference, source, duration_s, seed, arrival_model):
    entries, routes = catalogs(adapter)
    config = template(adapter['map_name'], adapter['opendrive_sha256'], entries, routes)
    config.update(route_mode='random_turns', route_bundle=str(source), duration_s=duration_s,
                  seed=seed, arrival_model=arrival_model, od_profile='weighted',
                  entry_rates_vph=reference['entry_rates_vph'],
                  route_weights={rid: p for local in reference['route_probabilities'].values() for rid, p in local.items()})
    resolve(config, adapter['map_name'], adapter['opendrive_sha256'], entries, routes)
    return config


def realization_report(adapter, plan, parameters, reference, summary, rows, duration):
    entries, routes = catalogs(adapter)
    total = summary['actual_total']
    report = dict(actual_total=total, duration_s=duration, actual_total_vph=total*3600/duration,
                  requested_alpha=reference['alpha'], reference_capacity_vph=reference['estimated_capacity_vph'],
                  planned_total_vph=reference['target_total_vph'], dynamic_validated=False,
                  actual_by_entry=summary['actual_by_entry'], actual_by_route=summary['actual_by_route'])
    if not total:
        report.update(actual_capacity_vph=None, realized_alpha=None, resources=[],
                      route_share_total_variation=None, note='No trips realized; pressure cannot be evaluated.')
        return report
    distribution = empirical_distribution(entries, routes, rows, reference['route_probabilities'])
    actual = estimate(adapter, plan, parameters, distribution, 1)
    report.update(actual_distribution_sha256=digest(distribution), actual_capacity_vph=actual['estimated_capacity_vph'],
                  actual_bottleneck_signal_ids=actual['bottleneck_signal_ids'],
                  realized_alpha=report['actual_total_vph']/actual['estimated_capacity_vph'],
                  route_share_total_variation=.5*sum(abs(actual['route_shares'][rid]-share)
                                                   for rid, share in reference['route_shares'].items()))
    reference_resources = {r['signal_id']: r for r in reference['resources']}
    resources = []
    for resource in actual['resources']:
        sid = resource['signal_id']
        visits = sum(summary['actual_by_route'].get(rid, 0)*n for rid, n in resource['route_visit_counts'].items())
        flow = visits*3600/duration
        planned = reference_resources[sid]['target_flow_vph']
        resources.append(dict(signal_id=sid, visits=visits, actual_flow_vph=flow, planned_flow_vph=planned,
                              flow_delta_vph=flow-planned, capacity_vph=resource['capacity_vph'],
                              actual_v_over_c=flow/resource['capacity_vph'] if resource['capacity_vph'] else None,
                              parameter_status=resource['parameter_status']))
    report['resources'] = resources
    return report
