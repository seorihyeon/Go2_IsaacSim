"""Predeclare onset/ramp diagnostic after a state-dependent plateau was observed."""
from pathlib import Path
import json
from prepare_probes import ramp,rows_of,BASE,ROOT
assert not (ROOT/'probe_extension.json').exists()
source='eval8141_original_reverse_goal_baseline';rows=rows_of(BASE/'results'/source/'trace.csv')
jobs=[]
for name,n,kind,target in [('early_step',1,'step',-.15),('early_ramp',1,'ramp',-.15),('late_step',30,'step',-.15),('stalled_smaller',80,'ramp',-.13)]:
    prefix=[[r['applied_'+a] for a in ['vx','vy','wz']] for r in rows[:n]]
    commands=[[target,0,0]]*80 if kind=='step' else ramp([target,0,0],prefix[-1],80)
    jobs.append(dict(name='extension_'+name,source=source,mode='original',branch_id=n,prefix=prefix,commands=commands,
        arm='onset_extension',target=target,repetition=1,input_shape=kind,total_stand_before_command_s=2+n*.1,
        drive_rate_violation_steps=1 if kind=='step' else 0))
(ROOT/'probe_extension.json').write_text(json.dumps(dict(jobs=jobs,
    trigger='Pure -0.15 after stalled A had near-zero sustained motion, while same amplitude from B state moved. Historical v6 step probes began after 2s; current navigation begins after 5s.',
    hypothesis='Stand duration and gradual command onset change low-speed policy response; test onset separately from cost.',
    scope='Plant diagnosis only. Step cases obey amplitude but deliberately violate first-step slew; not a deployable controller or fair closed-loop performance comparator.',
    main_twenty_jobs_unchanged=True),indent=2),encoding='utf-8')
print('ONSET_EXTENSION_PREDECLARED',len(jobs))
