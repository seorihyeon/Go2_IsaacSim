from pathlib import Path
import json,csv,html
from trace_io import np
from footprint import safety_bounds
from report_outcomes import outcome_flags
R=Path(__file__).resolve().parent
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':10})
p=json.loads((R/'protocol.json').read_text());validation=json.loads((R/'mixed_model_validation.json').read_text());stall_list=json.loads((R/'results/stagnation.json').read_text())['trials'];accuracy=json.loads((R/'results/actual_input_prediction.json').read_text())
assert len(stall_list)==len(accuracy)==35 and len({x['trial'] for x in stall_list})==len({x['trial'] for x in accuracy})==35
stalls={x['trial']:x for x in stall_list}
LABEL={'original':'기존 MPPI','prior':'수정 전 v11','refit':'모델 개선','structured':'모델＋후보 개선','best':'모델＋후보＋직접 선택'}
GOAL={'reverse_near':'뒤0.45m','reverse_goal':'뒤0.9m','lateral_goal':'옆1m'};colors=['#77869d','#c77a4e','#7a70aa','#348c9e','#17915c']
trials=[];raw={};envelope_details=[]
for t in p['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";folder=R/'results'/name;s=json.loads((folder/'selection_audit.json').read_text())['summary'];st=stalls[name]
    trials.append(dict(name=name,**s,goal_time=float(json.loads((folder/'result.json').read_text())['goal_time']),**outcome_flags(s['arrival_with_original_stopping_definition'],s['strict_stopping_pass'],s['position_error_m']),progress_stall_s=st['progress_stall_s'],translation_stall_s=st['translation_stall_s'],eligible_stall_blocks=sum(b['active'] and b['command_active_fraction']>=.8 for b in st['blocks'])))
    raw[name]=list(csv.DictReader((folder/'trace.csv').open()))
    if s['envelope_violation_physics_samples']:
        bounds=safety_bounds();bad=[r for r in csv.DictReader((folder/'physics_trace.csv').open()) if int(r['envelope_violation'])]
        excess=[max(0.,bounds[0]-float(r['body_xmin']),float(r['body_xmax'])-bounds[1],bounds[2]-float(r['body_ymin']),float(r['body_ymax'])-bounds[3]) for r in bad]
        envelope_details.append(dict(trial=name,mode=t['mode'],seed=t['seed'],mission=t['mission'],physical_samples=len(bad),first_time_s=float(bad[0]['t']),maximum_fixed_footprint_excess_m=max(excess),bounds=bounds,classification='Original frozen failure criterion retained;not synonymous with obstacle collision'))
assert len(trials)==35 and {a['trial'] for a in accuracy}=={t['name'] for t in trials}
def med(v):return float(np.median(v))
agg=[]
for mission in GOAL:
    for mode in p['arms']:
        g=[t for t in trials if t['mission']==mission and t['mode']==mode];agg.append(dict(mission=mission,mode=mode,n=len(g),success=sum(t['operational_success'] for t in g),legacy_arrival=sum(t['legacy_arrival'] for t in g),strict25=sum(t['strict25'] for t in g),final_m=med([t['position_error_m'] for t in g]),min_m=min(t['position_error_m'] for t in g),max_m=max(t['position_error_m'] for t in g),translation_stall_s=med([t['translation_stall_s'] for t in g]),progress_stall_s=med([t['progress_stall_s'] for t in g]),compute_ms=med([t['median_compute_ms'] for t in g]),p95_compute_ms=med([t['p95_compute_ms'] for t in g])))
for a in agg:
    successful=[t['navigation_elapsed_s'] for t in trials if t['mission']==a['mission'] and t['mode']==a['mode'] and t['operational_success']]
    a['successful_navigation_s']=med(successful) if successful else None
near=next(t for t in agg if t['mission']=='reverse_near' and t['mode']=='best');near_mean=next(t for t in agg if t['mission']=='reverse_near' and t['mode']=='structured');resolved=near['strict25']==3
summary=dict(trials=trials,aggregates=agg,stable_near_resolution=resolved,model_gate_passed=validation['passed'])
clarification=dict(reason='legacy arrival field precedes maximum-zero excursion check in frozen analyze.py;combine existing strict stopping flag for declared operational success',thresholds_unchanged=True,frozen_analysis_unchanged=True,
    changed_vs_legacy=[t['name'] for t in trials if t['legacy_arrival']!=t['operational_success']],strict_stop_unconfirmed=[t['name'] for t in trials if t['strict_stopping_pass'] is None])
(R/'evidence/outcome_aggregation_clarification.json').write_text(json.dumps(clarification,indent=2),encoding='utf-8')
(R/'results/summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
(R/'results/envelope_details.json').write_text(json.dumps(envelope_details,indent=2),encoding='utf-8')
with (R/'results/trial_metrics.csv').open('w',newline='',encoding='utf-8-sig') as f:
    fields=['name','mode','mission','seed','verdict','position_error_m','arrival_with_original_stopping_definition','strict_stopping_pass','maximum_final_zero_displacement_m','legacy_arrival','operational_success','strict25','navigation_elapsed_s','elapsed_from_goal_s','translation_stall_s','progress_stall_s','eligible_stall_blocks','footprint_overlap_physics_samples','envelope_violation_physics_samples','fallen_physics_samples','normal_rate_violation_samples','emergency_or_terminal_rate_exceptions','median_compute_ms','p95_compute_ms']
    w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(trials)
fig,axes=plt.subplots(1,3,figsize=(13,4),layout='constrained')
for ax,(mission,title) in zip(axes,GOAL.items()):
    for i,mode in enumerate(p['arms']):
        g=[t for t in trials if t['mission']==mission and t['mode']==mode];vals=[t['position_error_m'] for t in g];ax.scatter([i]*len(vals),vals,color=colors[i]);ax.plot([i-.18,i+.18],[med(vals)]*2,color=colors[i],lw=3)
    ax.axhline(.25,color='#aaa',ls='--');ax.set(xticks=range(5),xticklabels=['기존','수정 전','모델','모델+후보','직접 선택'],ylabel='최종 목표 거리 [m]',title=title);ax.tick_params(axis='x',rotation=25)
fig.savefig(R/'figures/final_error.png',dpi=150);plt.close(fig)
fig,axes=plt.subplots(1,3,figsize=(13,4.3),layout='constrained',sharey=True)
for ax,seed in zip(axes,p['held_out_seeds']):
    for i,mode in enumerate(p['arms']):
        t=next(t for t in trials if t['mode']==mode and t['mission']=='reverse_near' and t['seed']==seed);rr=raw[t['name']];ax.plot([float(r['t'])-t['goal_time'] for r in rr],[float(r['goal_distance']) for r in rr],color=colors[i],label=LABEL[mode])
    ax.axhline(.25,color='#999',ls='--');ax.set(title=f'뒤0.45m · seed{seed}',xlabel='목표 요청 후 [s]',ylabel='목표 거리 [m]');ax.legend(fontsize=7)
fig.savefig(R/'figures/near_progress.png',dpi=150);plt.close(fig)
fig,axes=plt.subplots(5,1,figsize=(12,11),layout='constrained')
for ax,mode,c in zip(axes,p['arms'],colors):
    t=next(t for t in trials if t['mode']==mode and t['mission']=='reverse_near' and t['seed']==8841);rr=raw[t['name']]
    ax.plot([float(r['t'])-t['goal_time'] for r in rr],[float(r['applied_vx']) for r in rr],color=c,ls='--',label='실제 적용 속도 명령');ax.plot([float(r['t'])-t['goal_time'] for r in rr],[float(r['vx']) for r in rr],color=c,label='실제 몸통 vx');ax.set(title=LABEL[mode]+' · seed8841',xlabel='목표 요청 후 [s]',ylabel='vx [m/s]');ax.legend(fontsize=8)
fig.savefig(R/'figures/command_body.png',dpi=150);plt.close(fig)
def table(headers,data):return '<div class="scroll"><table><tr>'+''.join('<th>'+html.escape(str(h))+'</th>' for h in headers)+'</tr>'+''.join('<tr>'+''.join('<td>'+str(x)+'</td>' for x in row)+'</tr>' for row in data)+'</table></div>'
modelrows=[]
for kind in ['stationary','moving']:
    g=validation['groups']['holdout_fresh_'+kind]
    for mode in ['old','refit']:
        z=g[mode];modelrows.append([kind,mode,z['xy3_m']['n'],f"{z['xy3_m']['median']:.3f}",f"{z['xy3_m']['p90']:.3f}",f"{z['pred_excursion_m']['p90']:.3f}",f"{z['pred_mean_speed']['p90']:.3f}"])
tableagg=table(['목표','방식','도달·정지','그중 최종≤25cm','최종거리 median[범위]m','몸통정체/진행정체 median s','성공 시 주행종료 중앙값 s','계산 median/p95 ms'],[[GOAL[a['mission']],LABEL[a['mode']],f"{a['success']}/{a['n']}",f"{a['strict25']}/{a['n']}",f"{a['final_m']:.3f}[{a['min_m']:.3f},{a['max_m']:.3f}]",f"{a['translation_stall_s']:.0f}/{a['progress_stall_s']:.0f}",f"{a['successful_navigation_s']:.2f}" if a['successful_navigation_s'] is not None else 'N/A',f"{a['compute_ms']:.1f}/{a['p95_compute_ms']:.1f}"] for a in agg])
predrows=[];coverage=[];coverage_rows=[]
for mode in p['arms']:
    g=[x for x in accuracy if x['mode']==mode]
    for key in ['old','refit']:
        vals=[med([w[key]['xy3_m'] for w in a['windows']]) for a in g if a['windows']];predrows.append([LABEL[mode],key,f'{len(vals)}/{len(g)}',sum(len(a['windows']) for a in g),f'{med(vals):.3f}' if vals else 'N/A'])
    for mission in GOAL:
        subset=[a for a in g if a['mission']==mission];included=[a['trial'] for a in subset if a['windows']];omitted=[a['trial'] for a in subset if not a['windows']]
        coverage.append(dict(mode=mode,mission=mission,included=included,omitted=omitted));coverage_rows.append([LABEL[mode],GOAL[mission],f'{len(included)}/{len(subset)}',', '.join(str(a['seed']) for a in subset if not a['windows']) or '없음'])
(R/'results/prediction_coverage.json').write_text(json.dumps(coverage,indent=2),encoding='utf-8')
verdict='통과' if resolved else '미통과';totals={k:sum(t[k] for t in trials) for k in ['optimizer_frames','physics_samples','footprint_overlap_physics_samples','envelope_violation_physics_samples','fallen_physics_samples','normal_rate_violation_samples','emergency_or_terminal_rate_exceptions']}
failure_counts={k:sum(t[k]>0 for t in trials) for k in ['footprint_overlap_physics_samples','envelope_violation_physics_samples','fallen_physics_samples']}
detail_table=table(['목표','방식','seed','실제 판정','최종 거리 m','몸통 정체 s','물리 기록'],[[GOAL[t['mission']],LABEL[t['mode']],t['seed'],t['verdict'],f"{t['position_error_m']:.3f}",t['translation_stall_s'],f'<a href="results/{t["name"]}/navigation.gif">주행 GIF</a> · <a href="results/{t["name"]}/selection_audit.json">감사 JSON</a>'] for t in trials])
txt=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Go2 혼합 응답 모델·후보 개선 v13</title><style>body{{font:16px/1.8 'Malgun Gothic',sans-serif;max-width:1250px;margin:35px auto;padding:0 24px;color:#253d42;background:#fafbf9}}h1{{font-size:30px;line-height:1.4}}h2{{margin-top:2em}}img{{width:100%;height:auto}}table{{border-collapse:collapse;width:100%;font-size:13px}}th,td{{padding:9px;border-bottom:1px solid #d8e1dc;text-align:left;vertical-align:top}}th{{background:#e7efeb}}.scroll{{overflow-x:auto}}.lead{{padding:15px 20px;border-left:5px solid #18816a;background:#edf5ef}}a{{color:#087781}}</style>
<h1>정체하는 혼합 명령의 모델·후보 개선과 새 seed 검증</h1><p>2026-12-12 · 실제 Isaac Sim 6.2.0 · 주 평가 35회 · 새 seed 8841/8842/8843</p><div class="lead"><strong>직접 선택군의 근거리 사전 운영 기준: {verdict}</strong><p>직접 선택군은 뒤 0.45m 목표의 도달·정지 {near['success']}/3회, 그중 최종 거리 25cm 이하 {near['strict25']}/3회입니다.</p><p>가중평균을 유지한 모델·후보 개선군은 도달·정지 {near_mean['success']}/3회, 최종 25cm 이하 {near_mean['strict25']}/3회입니다. 이 비교군의 성과와 직접 선택군의 사전 판정은 구분합니다. 예측 모델 사전 검증은 {'통과' if validation['passed'] else '미통과'}했습니다.</p></div>
<h2>무엇을 바꿨나</h2><p>v12에서 발견한 혼합 명령의 정체와 방향 비대칭을 반영하기 위해, 목표 없는 새36개 물리 에피소드(총990.8초)를 수집했습니다. 기존38개와 개발용17개를 포함해 총91개를 구성했습니다. 학습65개·검증14개·최종확인12개로 나누고 학습용65개로 같은57-32-32-6 NARX를 재학습했습니다. v12의중복r2·내비게이션·재생은학습에서제외했습니다. 새데이터는24/6/6 train/validation/holdout으로분리했고,30단계 recursive 상태·pose손실과정체창5배가중을사용했습니다. holdout은한번확인하고주행결과로재튜닝하지않았습니다.</p>
<p>개발17개는이전실패기록을보고선정한사후진단조건의r1입니다. 기존38개와새36개는초기낙하가명령배열에포함되고,개발17개는2초사전안정화뒤배열입니다. 모든학습이력은각배열2.4초이후이며이수집조건차이까지동일하다고주장하지않습니다.</p>
{table(['방식','응답 모델','후보','출력'],[['기존 MPPI','원형 follower','원형 Gaussian','기존 γ·평균·SG'],['수정 전 v11','기존 NARX','450 primitive＋1550 AR','critic-only 평균·SG'],['모델 개선','새 NARX','수정 전과 동일','동일 평균·SG'],['모델＋후보 개선','새 NARX','1000 구조화＋1000 AR','동일 평균·SG'],['모델＋후보＋직접 선택','새 NARX','바로 위와 동일','입력·예측충돌검사를통과한최소비용후보 직접 실행·SG 우회']])}
<p>새 후보는20앵커×5유지시간×10중복과1000AR Gaussian입니다. 순수 후진·회전 없는 대각 이동·정지 전환을 포함합니다.20앵커 모두의 실제 이동을 실증 보장한 집합이라는 뜻은 아닙니다. 직접 선택군은 가중평균 MPPI와 다른 샘플링 MPC이며, 후보 개선만의 효과로 설명하지 않습니다. 앞의 두 개선군과 비교해 모델·후보·선택 변경을 구분합니다. <a href="DESIGN_ko.md">설계와 판정 기준</a></p>
<p>같은 후보라는 표현은 생성 규칙과 후보 수가 같다는 뜻입니다. 서로 다른 폐루프 제어에서는 관측 상태와 직전 계획이 달라지므로 매 시각의 후보 행렬까지 같다는 뜻은 아닙니다. 동일 seed의 첫 잡음 배열을 대조하고 이후에는 각 실행의 실제 상태·입력으로 검증했습니다.</p>
<h2>모델은 정체와 이동을 구별했나</h2>{table(['새holdout 구간','모델','겹치는창 수','3초오차median m','3초오차p90 m','예측최대변위p90 m','예측평면속력p90 m/s'],modelrows)}
<p>정체 구간은 실제 평균 평면속력&lt;.01m/s 및 실제최대변위&lt;.02m입니다. 예측최대변위p90≤.05m·예측평면속력p90≤.02m/s와 기존 대비오차개선을 요구해, 끝점만 우연히상쇄되는예측을막았습니다. 이동구간은실제3초변위≥.06m·평균속력&gt;.03m/s이며오차p90≤.20m와median악화≤.02m를요구했습니다. 전부정지라고예측하는퇴행도검사합니다. 창은겹치므로독립반복/유의성으로읽지않습니다. 주게이트는 <a href="mixed_model_validation.json">혼합응답 검증</a>이며 기존aggregate gate는보조입니다.</p>
<h2>동일 제약의 새 seed 주행 35회</h2>{tableagg}<img src="figures/final_error.png"><details><summary>35회 실행별 판정과 실제 주행 영상</summary>{detail_table}</details>
<p>뒤각목표·각군은3회,옆목표·각군은1회입니다. seed는optimizer잡음만바꾸며물리계는고정입니다. 기존도달·정지는Nav2반경.25m·heading자유·사후거리≤.35m·zero이후최대이동≤.05m·충돌/범위초과/낙상없음입니다. 최종시점≤.25m는별도부분집합이며정지구간전체25cm유지검사는아닙니다. best3/3이두기준을모두통과할때만안정적해소로부르며수학적안정성증명은아닙니다.</p>
<p>개발 seed8850의 새 런타임 5회와 이전 런타임 대조 2회는 본 평가 35회에 포함하지 않았습니다.</p>
<p>주행 종료 시간은 목표 요청부터 도달 후 정지 확인을 거쳐 주행 루프가 끝날 때까지의 시뮬레이션 시간입니다. 별도 물리 안정화 tail은 제외하며, 성공한 실행만 집계했습니다. 벽시계 실행 시간이나 최초 도달 시각과는 구분합니다.</p>
<p>근거리에서 직접 선택·SG 우회 구성의 주행 종료 시간 중앙값은 {near['successful_navigation_s']:.1f}초로 가중평균형의 {near_mean['successful_navigation_s']:.1f}초보다 짧았습니다. 반면 최종 25cm 기준은 각각 {near['strict25']}/3과 {near_mean['strict25']}/3이었습니다. 직접 선택이 일관되게 우월한 결과라기보다 속도와 정지 정확도 사이의 차이로 해석해야 합니다.</p>
<details><summary>도달·정지 집계와 원시 플래그</summary><p>원시 legacy 도달 플래그는 최대 zero 이동량 검사를 반영하지 않으므로 그대로 보존하고, 집계 성공은 legacy 플래그와 strict_stopping_pass=True를 함께 만족할 때로 정의했습니다. 최종 25cm 판정도 이 성공의 부분집합입니다. 선언된 5cm 정지 기준을 합성한 것으로 임계값과 동결된 분석 코드는 바꾸지 않았습니다. legacy와 달라진 실행은 {len(clarification['changed_vs_legacy'])}개, 정지 검사가 미확정인 실행은 {len(clarification['strict_stop_unconfirmed'])}개입니다. <a href="evidence/outcome_aggregation_clarification.json">집계 대조 기록</a></p></details>
<h2>가까운 뒤쪽 목표의 정체가 해결됐나</h2><img src="figures/near_progress.png"><img src="figures/command_body.png"><p>몸통정체/진행정체는v11의비중첩완전1초구간기준을유지했습니다. 각끝난구간의previous source ACK가모두fresh0,목표밖,80%이상적용명령평면norm≥.03m/s이고목표거리진척&lt;.02m일때진행정체,그중실제평면속력평균&lt;.01m/s일때몸통정체입니다. 명령이작은정지·불완전구간은제외하므로0초가모든정지부재의증명은아닙니다. 방향전환·횡이동도허용하여순수후진완주와구분합니다.</p>
<p>몸통 속도 그림은 seed8841의 vx 성분을 보여줍니다. 횡이동과 회전도 허용하며, 정체 판정에는 vx만이 아니라 실제 평면 속력 전체를 사용합니다. 뒤 0.45m는 기준 시작 위치와 목표 사이의 거리이며, 안정화 후 실제 초기 거리는 약 0.418m입니다. 각 구성은 같은 초기 상태에서 출발했습니다.</p>
<h2>새 주행 입력에서의 예측 오차</h2>{table(['실제주행군','재예측모델','포함실행/7','예측창','실행별median의median 3초오차m'],predrows)}<p>각실행의실제6단계이력과실제미래적용입력으로기존/새모델을재예측하고실제pose를정답으로삼았습니다. 같은실행안에서는같은입력·상태비교입니다. 서로다른주행군끼리는상태/입력분포가달라직접적인모델우열로읽으면안됩니다. 빠른 도착이나 조기 중단 등으로3초fresh창이없는실행은제외합니다. 아래목표별포함수와제외seed를표시하며,요약값의분포가전체7실행과다를수있습니다. <a href="results/actual_input_prediction.json">전체창</a> · <a href="results/prediction_coverage.json">제외실행명</a></p>{table(['방식','목표','포함실행/전체','제외seed'],coverage_rows)}
<h2>제약과 실제 적용·계산 시간</h2><p>총{totals['optimizer_frames']:,} optimizer호출·{totals['physics_samples']:,}개200Hz물리표본을검사했습니다. 충돌{failure_counts['footprint_overlap_physics_samples']}개실행/{totals['footprint_overlap_physics_samples']}표본,고정전신외곽범위초과{failure_counts['envelope_violation_physics_samples']}개실행/{totals['envelope_violation_physics_samples']}표본,낙상{failure_counts['fallen_physics_samples']}개실행/{totals['fallen_physics_samples']}표본입니다. 정상입력변화율위반{totals['normal_rate_violation_samples']}회,강제/종료zero의변화율예외{totals['emergency_or_terminal_rate_exceptions']}회는별도기록했습니다.</p>
<p>전신외곽범위초과는발을포함한실제collider가고정된몸통기준풋프린트경계를넘은경우이며실제장애물충돌이나관절의기계적한계초과와동일하지않습니다. 같은기준으로즉시중단하고실패로분류했습니다. <a href="results/envelope_details.json">해당실행·초과표본수·최대초과길이</a></p>
<p>이번 NARX는 몸통 속도·roll·pitch·높이를 예측하며 발 좌표나 전신 외곽을 직접 예측하지 않습니다. 몸통 응답 예측의 개선과 발 외곽 유지의 검증은 별개입니다.</p>
<p>입력전진.30/후진.15/횡.20m/s,yaw.70rad/s,평면norm.30m/s,Δ(.06,.04,.15)/.1초,3초horizon,2000슬롯,27collider·3cm pad,5critic와가중치·T·goal/progress/정지규칙은동일합니다. 물리몸통속도를이명령한계로강제한다는의미는아닙니다. 직접선택군만SG를우회하며선택bank·투영후계획·ACK·실제200Hz입력을대조했습니다. 예측충돌검사는근사모델에근거하므로실제충돌·발의전신범위유지를보장하지않으며실제물리위반은별도로집계합니다.</p>
<p>계산표는실행별median의중앙값과실행별p95의중앙값이며전체프레임을합친pooled p95가아닙니다. 측정은trace.begin~finish내부구간으로초기관측준비등일부단계와gzip압축·파일I/O전체를제외합니다. 모델shadow와추가후보guard계산은포함합니다. 원형은같은NNshadow예산이없고직접선택은추가NNguard검색이있으므로구성별연산량차이가있습니다.</p>
<p>각목표에서기존MPPI→수정전→모델개선→모델+후보→직접선택의고정순서로실행했습니다. 물리device와제어계산은CPU이며컨테이너의OMP_NUM_THREADS=1,CPU affinity나스케줄러는통제하지않았습니다. 같은PC의다른상시컨테이너는정지시키지않았습니다. 물리는계산중정지하므로실시간10Hz운용검증은아닙니다.</p>
<h2>검증·재현 자료</h2><p><a href="protocol.json">동결된소스·모델·이미지·일정</a> · <a href="data_protocol.json">91개데이터분할</a> · <a href="results/trial_metrics.csv">실행별CSV</a> · <a href="results/summary.json">집계JSON</a> · <a href="results/stagnation.json">1초구간별정체</a> · <a href="evidence/old_native_preservation.json">이전런타임실제동작보존</a> · <a href="evidence/model_build_checks.json">배포모델·후보·변형검사</a> · <a href="evidence/fast_math_mutations.json">실제옵션비용검사</a> · <a href="../navigation_reverse_response_diagnosis_v12/report.html">이전원인진단</a></p>
<p>각results/실행폴더에실제physics_trace.csv·링크변환·scene.png·주행GIF·selection_audit.json이있고,실행_optimizer에는전체후보·비용·가중평균·선택index·계획·실제ACK원시배열이있습니다. pre-guard계획은강제정지시실제적용계획이아닙니다. 원본v10/v11/v12는수정하지않았습니다.</p>
<p><strong>NVIDIA의Isaac Sim Go2정책·정적방·정확한시뮬레이터위치/raycast조건입니다. 실제Go2 EDU의SPORT·SLAM/센서잡음·실시간·다른물리계에대한성능보장은아닙니다.</strong></p></html>'''
(R/'report.html').write_text(txt,encoding='utf-8')
print('REPORT_V13_CREATED',len(trials),resolved);print(json.dumps(agg,ensure_ascii=False))
