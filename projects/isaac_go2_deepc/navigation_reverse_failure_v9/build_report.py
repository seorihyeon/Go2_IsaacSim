"""Publish evidence-based separation of objective, model, bank and plant response."""
from pathlib import Path
import sys,json,math,html,statistics
ROOT=Path(__file__).resolve().parent;BASE=ROOT.parent/'navigation_mppi_sync_v8';sys.path.insert(0,str(BASE))
from trace_io import np
from analyze_existing import rows_of,model_rollout
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
plt.rcParams['font.family']='Malgun Gothic';plt.rcParams['axes.unicode_minus']=False
N={'original':'기존 MPPI','mean':'유효 후보 평균','best':'최저비용 직접'}
def table(head,rows):
    return '<div class="scroll"><table><tr>'+''.join('<th>'+h+'</th>' for h in head)+'</tr>'+''.join('<tr>'+''.join('<td>'+str(v)+'</td>' for v in r)+'</tr>' for r in rows)+'</table></div>'
def main():
    existing=json.loads((ROOT/'results/existing_summary.json').read_text());probes=json.loads((ROOT/'results/probe_summary.json').read_text())
    costs=json.loads((ROOT/'results/cost_ablation_summary.json').read_text());witness=json.loads((ROOT/'results/feasible_reverse_witnesses.json').read_text())
    assert len(existing)==9 and len(probes)==24
    figures=ROOT/'figures';figures.mkdir(exist_ok=True)
    fig,ax=plt.subplots(figsize=(12,4.5),layout='constrained');x=np.arange(9);p=[];a=[]
    for t in existing:
        q=next(q for q in t['prediction'] if q['horizon_s']==2.9 and q['variant']=='executed_suffix');p.append(q['mean_predicted_progress_m']);a.append(q['mean_actual_progress_m'])
    ax.bar(x-.18,p,.36,label='예측한 목표 접근');ax.bar(x+.18,a,.36,label='동일 실제 입력의 실제 접근')
    ax.set_xticks(x,[N[t['mode']]+'\n'+str(t['seed']) for t in existing],fontsize=8);ax.set_ylabel('2.9초 창 평균 목표 접근 [m]');ax.axhline(0,color='black',lw=.7);ax.legend();ax.grid(axis='y',alpha=.2)
    fig.savefig(figures/'matched_prediction.png',dpi=160);plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(15,4.7),layout='constrained')
    for mode,ax in zip(N,axes):
        for arm,label in [('actual_future','원래 후속 입력'),('frozen_plan','계획 2.9초 고정'),('pure_reverse29','순수후진 2.9초'),('pure_reverse80','순수후진 8초')]:
            name=mode+'_'+arm;s=next(s for s in probes if s['name']==name);rows=rows_of(ROOT/'results/probes'/name/'physics_trace.csv');drive=[r for r in rows if r['phase']=='drive']
            ax.plot(np.arange(1,len(drive)+1)*.005,[math.hypot(r['x']-.6,r['y']) for r in drive],label=label)
            if arm=='pure_reverse80':
                spec=json.loads((ROOT/'work'/(name+'_spec.json')).read_text());start=np.array(s['predicted_final_pose']);d0=s['initial_goal_error_m']
                result=json.loads((ROOT/'results/probes'/name/'result.json').read_text());parent=rows_of(BASE/'results'/spec['source']/'trace.csv');v=[parent[79][a] for a in ['vx','vy','wz']]
                pred=model_rollout(result['branch_pose'],v,spec['commands']);ax.plot(np.arange(1,81)*.1,np.linalg.norm(pred[:,:2]-[.6,0],axis=1),'--',color='black',label='순수후진 모델 예측')
        ax.axhline(.25,color='gray',ls=':');ax.set(title=N[mode]+'의 t=8초 상태',xlabel='분기 후 시간 [s]',ylabel='목표 거리 [m]');ax.grid(alpha=.2);ax.legend(fontsize=7)
    fig.savefig(figures/'same_state_forks.png',dpi=160);plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(12,4.5),layout='constrained')
    for s in probes:
        if s['arm']!='pure_sweep' or s['repetition']!=1:continue
        rows=rows_of(ROOT/'results/probes'/s['name']/'physics_trace.csv');drive=[r for r in rows if r['phase']=='drive']
        axes[0].plot(np.arange(1,len(drive)+1)*.005,[s['initial_goal_error_m']-math.hypot(r['x']-.6,r['y']) for r in drive],label=f"vx={s['target']:.2f}")
    axes[0].set(xlabel='입력 시작 후 [s]',ylabel='목표 쪽 이동 [m]',title='5초 정지 후 점진 입력: 첫 반복');axes[0].legend()
    for s in probes:
        if s['arm']!='onset_extension':continue
        rows=rows_of(ROOT/'results/probes'/s['name']/'physics_trace.csv');drive=[r for r in rows if r['phase']=='drive']
        axes[1].plot(np.arange(1,len(drive)+1)*.005,[s['initial_goal_error_m']-math.hypot(r['x']-.6,r['y']) for r in drive],label=s['name'].replace('extension_',''))
    axes[1].set(xlabel='입력 시작 후 [s]',ylabel='목표 쪽 이동 [m]',title='정지 시간·step/ramp 추가 진단');axes[1].legend(fontsize=8)
    for ax in axes:ax.grid(alpha=.2)
    fig.savefig(figures/'response_and_onset.png',dpi=160);plt.close(fig)
    pred_rows=[]
    for t in existing:
        p=next(p for p in t['prediction'] if p['horizon_s']==2.9 and p['variant']=='executed_suffix')
        pred_rows.append([N[t['mode']],t['seed'],f"{t['mean_command_vx']:.3f}",f"{t['longest_strong_reverse_s']:.1f}",f"{p['mean_predicted_progress_m']:.3f}",f"{p['mean_actual_progress_m']:.3f}",f"{p['rmse_m']:.3f}"])
    fork_rows=[]
    for s in probes:
        if s['arm'] in ['pure_sweep','onset_extension']:continue
        fork_rows.append([N[s['source'].split('_')[1]],s['arm'],f"{s['drive_s']:.1f}",f"{s['predicted_goal_progress_m']:.3f}",f"{s['drive_goal_progress_m']:.3f}",f"{s['body_reverse_steady_speed_mps']:.3f}",s['entered_goal_tolerance_s'],s['envelope_violation_physics_samples']])
    pure_rows=[[s['name'],s.get('target'),f"{s['drive_goal_progress_m']:.3f}",f"{s['body_reverse_steady_speed_mps']:.4f}",f"{s['prediction_endpoint_error_m']:.3f}",f"{s['stop_max_displacement_m']:.3f}",s['envelope_violation_physics_samples']] for s in probes if s['arm'] in ['pure_sweep','onset_extension']]
    near_rest=sum(s['command_channel']['near_rest_frames'] for s in costs);no_strong=sum(s['command_channel']['near_rest_no_stronger_than_013'] for s in costs)
    cost_frames=[f for t in existing for f in json.loads((ROOT/'results'/t['source']/'cost_analysis.json').read_text())['frames']]
    cost_zero=sum(f['costs']['CostCritic']['max']==0 for f in cost_frames);coherent=sum(f['coherent_valid']>0 for f in cost_frames)
    abl_rows=[]
    for mode in N:
        for variant in ['current','no_gamma','goal_only','terminal_distance_only']:
            groups=[r for t in costs if ('_'+mode+'_') in t['source'] for r in t['aggregate'] if r['pool']=='same_valid_pool' and r['variant']==variant]
            n=sum(r['n'] for r in groups);mean=sum(r['mean_first_vx']*r['n'] for r in groups if r['n'])/n if n else 0
            abl_rows.append([N[mode],variant,n,f'{mean:.3f}',sum(r['coherent_reverse_frames'] for r in groups),sum(r['changed_from_current'] for r in groups)])
    checks=json.loads((ROOT/'results/analysis_checks.json').read_text());prefix_max=max(s['prefix_max_link_error'] for s in probes)
    replay_max=max(s['actual_future_link_error'] for s in probes if s['actual_future_link_error'] is not None)
    summary=dict(conclusion='원형 MPPI는 저속 응답을 과대평가한 예측 모델이 핵심이며, 평균/직접 선택은 지속 후진 후보 부족·짧고 혼합된 명령과 상태 의존적 보행 응답이 겹쳤다. 비용 가중치 하나 또는 평균 연산만으로 설명되지 않는다.',
        archived_far_trials=9,cost_frames=len(cost_frames),native_probes=len(probes),near_rest_frames=near_rest,no_strong_candidate_frames=no_strong,
        obstacle_cost_zero_frames=cost_zero,coherent_reverse_present_frames=coherent,prefix_max_link_error=prefix_max,actual_replay_max_link_error=replay_max,
        model_native_tensor_error=checks['correct_model_max_native_tensor_error'],probes=probes)
    (ROOT/'results/diagnosis_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    body=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Go2 0.9m 후진 실패 원인</title>
<style>body{{font:16px/1.75 'Malgun Gothic',sans-serif;background:#fafbf9;color:#243440;max-width:1250px;margin:40px auto;padding:0 24px}}h1{{line-height:1.3}}h2{{margin-top:2.5em}}.lead{{padding:18px 22px;border-left:5px solid #147d75;background:#edf4f0}}table{{border-collapse:collapse;width:100%;font-size:13px}}td,th{{padding:8px;border-bottom:1px solid #d5dfdb;text-align:left;vertical-align:top}}th{{background:#eaf0ec}}.scroll{{overflow:auto}}img{{max-width:100%}}a{{color:#126f78}}small{{color:#526875}}</style>
<p>Go2 후진 원인 진단 · v9 · 2026-12-11 시작</p><h1>왜 0.9m 뒤쪽 목표에서는 모두 실패했나?</h1>
<div class="lead"><strong>{summary['conclusion']}</strong><p>기존 실패 9회·{len(cost_frames):,}개 최적화의 원시 비용과 실제 입력을 분석하고, 실제 Isaac Sim Go2에서 {len(probes)}개 명령 개입을 새로 실행했습니다. 기존 v8 제어기·결과는 변경하지 않았습니다.</p></div>
<h2>원인을 구분한 판정</h2>
{table(['항목','확인한 근거','판정'],[
['비용 함수','장애물 CostCritic은 모든 실패 프레임에서0. Goal/PathFollow는 예측상의 접근을 보상. 같은 후보에서 gamma제거·목표거리만 사용한 순위도 비교.','비용이 후진을 일괄 금지한 상황은 아님. 짧은 계획·초기 입력의 순위에는 영향을 주지만, 비용만 바꾸면 해결된다는 증거는 없음.'],
['예측 모델','실제 향후 입력을 그대로 넣어도 원형 MPPI의 2.9초 접근을 약0.29~0.33m로 예측하고 실제는0.045~0.067m.','고정 가속도 속도 추종 모델이 저속 보행 정책을 설명하지 못함. 동일 입력 비교이므로 미래 제어 재최적화 차이로 설명할 수 없음.'],
['후보 생성','정지에 가까운414개 프레임에서 전체 후보의 첫 적용 열에 -0.13 이하가 없음. 지속 후진 유효 후보는2264프레임 중1개에서만 존재.','측정 속도 주변으로 명령까지 잘라내는 예측 단계와 시간별 Gaussian 후보가 지속 후진을 충분히 공급하지 못함.'],
['Go2 저속 응답','같은 -0.15 순수 후진도 A 정체 상태와 B 상태에서 실제 이동이 크게 다름. 정지 시간·step/ramp 별도 진단.','이 시뮬레이션 보행 정책의 상태 의존적 응답이 확인됨. 물리 Go2 자체의 보편적 후진 불능이나 고정 deadband로 일반화할 수 없음.']])}
<h2>1. 실패의 직접 종료 사유</h2><p>기존 9회는 모두 navigation error105의 진전 감시 중단이었습니다. 설정은 12초 동안 기준점에서0.15m 이동하지 못하면 실패입니다. 이는 실패를 검출한 조건이며, 낮은 진전의 근본 원인은 아닙니다. 이 감시는 목표 접근만이 아니라 위치 이동을 보므로 옆으로 흔들리거나 멀어지는 움직임도 일시적으로 타이머를 갱신할 수 있습니다. 실제 장애물 겹침이나 경로 없음으로 끝난 시험과 구분합니다.</p>
<p>0.45m 목표의 Nav2 위치 허용오차는0.25m여서 약0.2m 정도의 이동만으로 진입할 수 있었습니다. 0.9m 목표에는 대략0.65m의 지속 이동이 필요합니다. 짧은 목표 성공이 긴 거리의 안정적인 보행을 증명하지는 않습니다. 정확한 시작 자세는 settling 후 기록을 사용했습니다.</p>
<h2>2. 같은 실제 입력으로 예측과 실제를 비교</h2><p>각 관측에서 이후 실제 적용된 입력을0.1/1/2.9초 동안 모델에 재생했습니다. 원래 계획과 나중에 바뀐 제어를 비교한 것이 아닙니다. 실제 명령은 반드시 다음 물리 구간의 applied 입력과 일치하는지 확인했습니다. 실행 suffix 기준 모델과 원형 scorer의 초기 속도 한 구간을 둔 모델을 모두 계산했습니다.</p>
{table(['방법','seed','평균 vx 명령','강한 후진 최장 유지 s','2.9초 예측 접근 m','동일 입력 실제 접근 m','위치예측 RMSE m'],pred_rows)}
<p>강한 후진 유지의 정의는 vx≤-0.12m/s의 연속 명령입니다. 위 값은 겹치는 예측 창의 기술 통계이며 독립 표본의 유의성 검정이 아닙니다. 원형 scorer의 초기 속도 한 구간을 포함해도 기존 MPPI의2.9초 위치예측 RMSE는0.220~0.284m로 컸습니다. 단순한 한 단계 시간 정렬만으로 차이가 사라지지 않았습니다. 원형 scorer를 독립 구현한 결과와 저장된 native trajectory tensor의 최대 차이는 {checks['correct_model_max_native_tensor_error']:.2g}였고, 잘못된 초기 시간 정렬 모델은 손계산·native 배열 대조에서 거부됐습니다.</p><img src="figures/matched_prediction.png" alt="동일 입력의 예측과 실제 접근">
<h2>3. 비용보다 먼저 후보가 빠지는 부분</h2><p>사용한 Nav2 MotionModel은 예측 속도만 계산하지 않고 <code>state.cvx(j-1)</code> 명령 후보 자체도 이전 예측 속도±a·dt로 제한합니다. 반환 offset은1이므로 정지 시 첫 적용 후보의 범위는 대략 ±2×0.6×0.1=±0.12m/s입니다. 측정 |vx|&lt;0.005인 {near_rest}개 관측 모두에서 -0.13 이하 후보 수는0이었습니다. 이는 모델 속도 제한과 실제 velocity-setpoint 입력의 의미가 일치하지 않을 수 있는 부분입니다.</p>
<p>위 ±0.12는 공통 최종 보호·마스킹 전 후보의 범위입니다. 직전 명령이0이면 별도의 명령 변화율 제약 때문에 첫 실제 입력은 최대 -0.06으로 제한되는 것이 의도한 동작입니다. 문제는 이후 setpoint를 더 올리거나 유지할 수 있어도, 측정 몸통 속도가 작으면 후보가 다시 그 속도 주변으로 제한된다는 점입니다. B/C는 이 후보를 선택·평균하며, A는 추가 SG 필터가 있어 실제 출력이 원 후보의 첫 열 범위와 반드시 같지는 않습니다. 현재 Go2 보행 정책과의 결합 가정 문제이며, stock Nav2의 수식 자체가 잘못됐다는 판정은 아닙니다.</p>
<p>지속 후진 후보의 진단 정의는 첫1초 vx평균≤-0.10, 최대|vy|≤0.08, 최대|wz|≤0.30이며 전체 입력·충돌 마스크도 통과해야 합니다. 이 정의의 후보가 있는 시점은 {coherent}/{len(cost_frames)}입니다. 이 임계값은 진단 정의이며 물리 Go2의 보편적인 gait 시작 임계값이 아닙니다.</p>
{table(['방법/관측 ID','수작업 후진 입력 제약','costmap 통과','같은 실행 모델의 후진 예측 m','기록된 유효 후보 최대 예측 m'],[[w['source']+'/'+str(w['id']),w['input_feasible'],w['costmap_guard_clear'],f"{w['executed_suffix_predicted_progress_m']:.3f}",None if w['maximum_recorded_valid_predicted_progress_m'] is None else round(w['maximum_recorded_valid_predicted_progress_m'],3)] for w in witness])}
<p>별도 ramp 후진은 입력 변화율·속도·같은 costmap 검사를 통과했습니다. 초기 t=3초에는 약0.42m 진전을 예측하지만, 기록된 유효 후보의 최대는 약0.12m였습니다. 이 표는 후보 커버리지의 증거이며, 기록하지 않은 전체 critic 비용까지 수작업 명령이 최소라는 주장은 아닙니다.</p>
<h2>4. 비용 순위의 영향과 한계</h2><p>장애물 비용이0인 프레임은 {cost_zero}/{len(cost_frames)}였습니다. 초기에 PathFollow가 향하는 점은 비용 거리식으로 역산하면 (1.1,0)으로, 실제 목표(0.6,0)와는0.5m 차이가 났습니다. 원래 근거리 경로 점을 향하는 항입니다. 모든2000개 endpoint에 대한 재구성 잔차도 확인했습니다. 따라서 이 값은 목표 좌표를 잘못 전달했다는 증거가 아닙니다.</p>
{table(['방법','동일 유효 후보의 비용 변경','유효 프레임 수','선택 후보 첫 vx 평균','지속후진 선택 프레임','원래 순위와 달라짐'],abl_rows)}
<p>gamma 제거, GoalCritic 단독, terminal distance 단독은 원래 후보의 오프라인 순위만 바꾼 검사입니다. 새 폐루프 성공률이 아닙니다. 없는 지속 후진 후보를 비용 변경으로 만들 수 없으며, 비용 계수만 조정해 근본 문제가 해결된다고 결론내리지 않았습니다.</p>
<h2>5. 동일한 실제 상태에서 명령만 바꾼 개입</h2><p>seed8141의 각 방법에서 t=8초까지 실제 입력을 전부 재생한 뒤 분기했습니다. 접두 구간의 모든 link pose 오차 최대 {prefix_max:.2g}, 원래 후속 입력의 실제 궤적 재현 오차 최대 {replay_max:.2g}입니다. 각 방법 사이의 상태가 같다는 뜻은 아니며, 같은 방법 안의 네 분기 사이 상태가 같다는 뜻입니다.</p>
{table(['원래 방법 상태','개입','기간 s','모델 예측 접근 m','실제 접근 m','후반 평균 후진 속도','0.25m 진입 시각','전신범위 초과 표본'],fork_rows)}
<img src="figures/same_state_forks.png" alt="같은 상태의 네 가지 입력 개입">
<p>순수 후진은 플랜트 응답을 조사하는 개입이며 장애물 회피·정확 정지 기능을 갖춘 공정한 대체 내비게이션 제어기는 아닙니다. 2.9초와8초의 최종 변위를 같은 시간 성능으로 비교하지 않았습니다. 비교 그래프의 공통 앞2.9초를 함께 확인할 수 있습니다.</p>
<h2>6. 초기 정지 상태의 저속 응답·추가 기동 시험</h2>
{table(['입력 시험','목표 vx','8초 목표 접근 m','후반 평균 후진 속도','모델 끝점 오차 m','정지 최대 이동 m','전신범위 초과 표본'],pure_rows)}
<p>기본 sweep은 같은5초 정지 상태에서0/-0.10/-0.13/-0.15를 점진 입력, 새 process로2회 반복했습니다. 같은 초기 조건을 재현하는 반복이며 센서 잡음·물리 파라미터 랜덤화는 아닙니다. 초기 관측에서 plateau가 보여, 2.1초/5초 정지와 step/ramp 기동을4개 추가했습니다. step 입력은 크기 한계는 지키지만 첫 변화율 한계를 일부러 넘기는 진단입니다. 배포 가능한 제어기로 평가하지 않습니다.</p>
<p>추가 기동 결과는 같은 진폭에서도 응답이 달라짐을 보여주며, step이 항상 ramp보다 좋다는 결론도 아닙니다. 이 시험은 정책 신경망·actuator·접촉·정지 상태 중 어느 내부 요소가 응답 차이를 만드는지까지 분리하지 않았습니다. 확인한 것은 전체 보행 시스템의 상태 의존적 입력–출력 응답입니다. 위치는 SLAM 추정이 아닌 실제 시뮬레이터 root/link pose를 사용했으므로 위치 인식 누락으로 설명한 결과가 아닙니다.</p>
<img src="figures/response_and_onset.png" alt="후진 속도 및 기동 방식 응답">
<h2>해결 우선순위와 검증 범위</h2><p>먼저 실제 보행 정책의 정지·저속 후진·정지에서 재기동하는 응답을 제어 가능한 범위로 정해야 합니다. 그다음 명령 setpoint와 실제 몸통 속도를 구분하는 예측 모델·후보 생성으로 바꾸고, 지속 입력과 진전을 고려한 비용을 재검증하는 순서가 타당합니다. 평균 대신 argmin만 쓰거나 gamma 하나를 바꾸는 것으로 현재 증거를 설명할 수 없습니다.</p>
<p>이 진단에서는 제어기를 고치거나 가중치를 재튜닝하지 않았습니다. 모든 native 입력·200Hz pose·27개 collision shape를 그대로 보존했으며, 이번24개는 장애물 겹침·전도·전신범위 초과 모두0이었습니다. 범위 감시는 응답 sweep처럼 기록용이며, 진단 주행은 장애물 겹침 또는 전도 때 중단합니다. 동일 기준을 통과한 폐루프 컨트롤러로 해석하면 안 됩니다. 실제 Go2 EDU 하드웨어·SPORT 모드·SLAM·측정 잡음·실시간 제어의 결과가 아닙니다.</p>
<h2>근거와 재현</h2><p><a href="results/diagnosis_summary.json">진단 요약</a> · <a href="results/existing_summary.json">9회 입력·예측 통계</a> · <a href="results/probe_summary.json">24개 native 검증</a> · <a href="results/cost_ablation_summary.json">비용 순위</a> · <a href="results/feasible_reverse_witnesses.json">후진 커버리지 증거</a> · <a href="probe_protocol.json">기본20개 사전 명세</a> · <a href="probe_extension.json">추가4개 명세·추가 이유</a> · <a href="results/analysis_checks.json">손계산·잘못된 모델 거부 검사</a> · <a href="../navigation_mppi_sync_v8/report.html">보존한 v8 비교</a></p>
<p>직접 확인한 Nav2 1.3.14 원본: <a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/include/nav2_mppi_controller/motion_models.hpp">MotionModel</a>, <a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/src/critics/goal_critic.cpp">GoalCritic</a>, <a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/src/critics/path_follow_critic.cpp">PathFollowCritic</a>, <a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/src/critics/path_align_critic.cpp">PathAlignCritic</a>. 수치는 연결된 실제 기록을 독립 재계산한 값입니다.</p></html>'''
    (ROOT/'report.html').write_text(body,encoding='utf-8')
    (ROOT/'findings_ko.txt').write_text(summary['conclusion']+'\n\n'+json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    print('DIAGNOSIS_REPORT_CREATED',len(probes),near_rest,no_strong)
if __name__=='__main__':main()
