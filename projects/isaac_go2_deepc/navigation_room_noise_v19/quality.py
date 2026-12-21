from room_results import *
from compare import REFERENCE,records,keyed
from test_observations import test
from test_room import checks
def params(p):
    s=p.read_text(encoding='utf-8-sig')
    return s[s.index('/controller_server:'):].strip()
def main(partial):
    check('quality');test();checks();out=[]
    for t in plan['trials']:
        n=t['name'];f=D/n
        if partial and not (f/'noise_audit.json').exists():continue
        log=Path('work')/(n+'_live_controller.yaml')
        controller=params(R/log)
        assert controller==params(REFERENCE/log),n
        assert all(x in controller for x in ['vx_min: -0.15','required_movement_radius: 0.12','movement_time_allowance: 4.0','vx_max: 0.3','time_steps: 30','batch_size: 2000','xy_goal_tolerance: 0.25','nav2_mppi_controller::MPPIController'])
        a=load(f/'selection_audit.json')['summary'];b=load(D/(n+'_precision.json'))
        assert b['largest_deployed_error']<1.e-7 and b['count']==a['optimizer_frames']
        assert a['seed']==t['seed'] and a['family']=='piece'
        src=D/(n+'_sources');check('delivery',src)
        assert all(sha(src/u)==h for u,h in load(src/'manifest.json').items())
        row,e=assess(t)
        assert row['first_bank']==keyed(REFERENCE/'results/trials.csv')[n]['first_bank']
        print(n,row['status'],round(row['error_m'],4),round(row['gap_m'],4),row['replans'])
        out.append(dict(name=n,controller_params_match=True,first_bank_match=True,source_match=True,optimizer_frames=a['optimizer_frames'],candidate_max_difference=b['largest_deployed_error'],zero_step_exceptions=json.dumps(a['rate_exception_reasons'])))
    if not partial:save('quality.csv',out)
if __name__=='__main__':main('--partial' in sys.argv)
