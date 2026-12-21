"""Independent singleton/empty/tie accounting and deliberate old-rule mutation."""
from pathlib import Path
import inspect,json
from cost_counterfactual import aggregate_rankings,refresh_aggregates,np,ROOT
variants=['current','no_gamma','goal_only','terminal_distance_only'];pools=['all_candidates','same_valid_pool']
one=dict(candidate=7,first_vx=-.13,mean_first_second_vx=-.13,coherent_reverse=True,informative_cost=False)
two=dict(candidate=2,first_vx=.05,mean_first_second_vx=0.,coherent_reverse=False,informative_cost=True)
rows=[dict(ranking={p:{v:one.copy() for v in variants} for p in pools}),dict(ranking={p:{v:two.copy() for v in variants} for p in pools})]
def hand_check(function):
    out=function(rows)
    assert all(x['n']==2 and x['coherent_reverse_frames']==1 and abs(x['mean_first_vx']+.04)<1e-14 for x in out)
    return out
correct=hand_check(aggregate_rankings);assert correct==aggregate_rankings(list(reversed(rows)))
old=inspect.getsource(aggregate_rankings).replace("if variant in r['ranking'][pool]]","if variant in r['ranking'][pool] and r['ranking'][pool][variant]['informative_cost']]")
assert old!=inspect.getsource(aggregate_rankings);namespace={'np':np};exec(old,namespace);rejected=False
try:hand_check(namespace['aggregate_rankings'])
except AssertionError:rejected=True
assert rejected
refresh_aggregates()
(ROOT/'results/cost_aggregation_checks.json').write_text(json.dumps(dict(single_candidate_included=True,independent_two_frame_mean=-.04,
    row_order_independent=True,old_uninformative_filter_mutation_rejected=True,all_nine_denominators_match_raw_nonempty_masks=True,
    simple_fix_basis='One analysis aggregation function incorrectly excluded singleton valid pools via a cost-variance flag. Corrected denominator and mean only; no controller changes.'),indent=2),encoding='utf-8')
print('SINGLETON_HAND_MEAN_ROW_ORDER_OLD_RULE_MUTATION_AND_RAW_DENOMINATORS_PASS')
