import json
from pathlib import Path
from collections import Counter
import sys

run = Path(sys.argv[1])
summary=json.loads((run/'summary.json').read_text())
visits = Counter()
safe=0
safe_active=0
ids=set()
for row in map(json.loads,(run/'trips.jsonl').open()):
    identifier=row['vehicle_id']
    assert identifier not in ids,identifier
    ids.add(identifier)
    status=row['completion_status']
    visits[status]+=1
    bad=(status in {'collision','signal_violation','actor_disappeared','lane_change_timeout'}
         or row.get('red_violation_observed',False) or row.get('lane_change_timeout_observed',False))
    if not bad and status in {'completed','diverted_exit'}:
        safe+=1
    if not bad and status=='drain_timeout_active':
        safe_active+=1
n=summary['planned_total']
assert len(ids)==n,(len(ids),n)
report=dict(complete=summary['fatal_error'] is None,sim_s=summary['sim_s'],planned=n,
            statuses=dict(visits),safe_finished=safe,safe_active=safe_active,
            end_pass_rate=safe/n,ideal_pass_rate=None if summary['fatal_error'] else (safe+safe_active)/n,
            threshold_pass=summary['fatal_error'] is None and safe/n>=.95,
            red_light_violations=summary.get('red_light_violation_vehicle_count'),
            fatal_error=summary['fatal_error'])
(run.parent/'passing_rates.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report))
