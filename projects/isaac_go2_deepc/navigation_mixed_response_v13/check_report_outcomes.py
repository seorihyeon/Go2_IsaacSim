import json
from pathlib import Path
from report_outcomes import outcome_flags
cases=[(True,False,.20,False,False),(True,True,.25,True,True),(True,True,.250001,True,False),(False,True,.20,False,False),(True,None,.20,False,False)]
for legacy,strict,distance,success,within25 in cases:
    result=outcome_flags(legacy,strict,distance);assert result==dict(legacy_arrival=legacy,operational_success=success,strict25=within25)
Path('evidence/outcome_boundary_checks.json').write_text(json.dumps(dict(passed=True,cases=cases,scope='Declared maximum-zero stopping check and final25 boundary;no threshold change'),indent=2),encoding='utf-8')
print('OUTCOME_STOP_AND_FINAL25_BOUNDARIES_PASS')
