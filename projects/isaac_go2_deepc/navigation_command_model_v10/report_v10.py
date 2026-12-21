"""Standalone figures and linked evidence from all frozen native results."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import json,csv,html,statistics,math
from trace_io import np
from analyze import read_rows
os.environ['MPLCONFIGDIR']=str(Path(__file__).resolve().parent/'work/matplotlib')
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Circle
plt.rcParams['font.family']='Malgun Gothic';plt.rcParams['axes.unicode_minus']=False
R=Path(__file__).resolve().parent;F=R/'figures';F.mkdir(exist_ok=True);p=json.loads((R/'protocol.json').read_text());m=json.loads((R/'model_validation.json').read_text())
LABELS={'original':'기존 MPPI＋공통 보호','command':'명령 후보 개선＋단순 응답','identified':'명령 후보 개선＋식별 응답'}
COLORS={'original':'#687685','command':'#147e8c','identified':'#cd7044'};GOALS={'reverse_near':'뒤쪽 0.45m','reverse_goal':'뒤쪽 0.9m','lateral_goal':'옆쪽 1m'}
trials=[];frames={};rows={}
for t in p['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";folder=R/'results'/name;a=json.loads((folder/'selection_audit.json').read_text());s=a['summary'];assert a['frames'] and s['normal_rate_violation_samples']==0
    assert json.loads((folder/'result.json').read_text())['goal_time']==3.0,'Figure time origins must match recorded goal time'
    s.update(name=name,success=s['verdict']=='arrived',final_within_25=s['verdict']=='arrived' and s['position_error_m']<=.25,mode=t['mode'],seed=t['seed'],mission=t['mission']);trials.append(s);frames[name]=a['frames'];rows[name]=read_rows(folder/'trace.csv')
assert len(trials)==21
accuracy=json.loads((R/'results/actual_input_model_accuracy.json').read_text());assert len(accuracy)==21
proposal=json.loads((R/'results/proposal_analysis.json').read_text());assert len(proposal['trials'])==14
def quant(v,q=.5):return float(np.quantile(v,q)) if len(v) else None
def fmt(v,n=3):return '—' if v is None else f'{v:.{n}f}'
aggregates=[]
for mission in GOALS:
    for mode in LABELS:
        group=[s for s in trials if s['mission']==mission and s['mode']==mode];ff=[f for s in group for f in frames[s['name']]]
        aggregates.append(dict(mission=mission,mode=mode,n=len(group),success=sum(s['success'] for s in group),final_within_25=sum(s['final_within_25'] for s in group),
            final_error_median=quant([s['position_error_m'] for s in group]),final_error_min=min(s['position_error_m'] for s in group),final_error_max=max(s['position_error_m'] for s in group),
            compute_median_ms=quant([f['compute_ms'] for f in ff]),compute_p95_ms=quant([f['compute_ms'] for f in ff],.95),primary_generate_median_ms=quant([f['primary_generate_ms'] for f in ff]),
            collision=sum(s['footprint_overlap_physics_samples'] for s in group),envelope=sum(s['envelope_violation_physics_samples'] for s in group),fall=sum(s['fallen_physics_samples'] for s in group),
            emergency_rate=sum(s['emergency_or_terminal_rate_exceptions'] for s in group),normal_rate=sum(s['normal_rate_violation_samples'] for s in group),guard_model_disagreement=sum(s['guard_model_disagreement_frames'] for s in group),
            frames=len(ff),physics_samples=sum(s['physics_samples'] for s in group),input_valid_median=quant([f['input_valid'] for f in ff])))
(R/'results/summary.json').write_text(json.dumps(dict(trials=trials,aggregates=aggregates),indent=2),encoding='utf-8')
fields=['name','mode','mission','seed','verdict','success','final_within_25','position_error_m','navigation_position_error_m','navigation_elapsed_s','maximum_final_zero_displacement_m','footprint_overlap_physics_samples','envelope_violation_physics_samples','fallen_physics_samples','optimizer_frames','median_input_valid','median_compute_ms','p95_compute_ms','median_primary_generate_ms','normal_rate_violation_samples','emergency_or_terminal_rate_exceptions','guard_model_disagreement_frames']
with (R/'results/trial_metrics.csv').open('w',newline='',encoding='utf-8-sig') as f:w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(trials)
# Independent heldout episodes, not overlapping windows treated as replications.
fig,axes=plt.subplots(1,2,figsize=(11.5,4.2),layout='constrained');episodes=list(m['metrics']['holdout']['identified']['episodes']);x=np.arange(len(episodes));width=.36
for label,color,offset,title in [('command_follower','#687685',-.18,'단순 follower'),('identified','#cd7044',.18,'식별 응답')]:
    vals=m['metrics']['holdout'][label];axes[0].bar(x+offset,[vals['episodes'][e]['median'] for e in episodes],width,color=color,label=title)
    axes[1].plot([.1,1,2.9,3],[vals['horizons'][str(i)]['xy_median_m'] for i in [1,10,29,30]],'o-',color=color,label=title)
axes[0].set(xticks=x,xticklabels=['후진','전진 후 후진','회전 후 후진','횡이동 후 후진','저속 계단','PRBS'],ylabel='3초 위치 예측 오차 median [m]',title='독립 holdout 6 episode');axes[0].tick_params(axis='x',labelrotation=20);axes[0].legend()
axes[1].set(xlabel='예측 시간 [s]',ylabel='위치 오차 median [m]',title='실제 저장 pose 기준, teacher forcing 없음');axes[1].legend();fig.savefig(F/'heldout_prediction.png',dpi=160);plt.close(fig)
fig,axes=plt.subplots(1,3,figsize=(13,4),layout='constrained')
for ax,(mission,title) in zip(axes,GOALS.items()):
    for index,mode in enumerate(LABELS):
        vals=[s['position_error_m'] for s in trials if s['mission']==mission and s['mode']==mode];ax.scatter([index]*len(vals),vals,color=COLORS[mode],s=55);ax.plot([index-.15,index+.15],[quant(vals)]*2,color=COLORS[mode],lw=3)
    ax.axhline(.25,ls='--',color='#889399',lw=1,label='Nav2 판정 반경 .25m');ax.set(xticks=[0,1,2],xticklabels=['기존','후보 개선','후보＋응답'],ylabel='물리 정지 후 최종 목표 거리 [m]',title=title);ax.tick_params(axis='x',labelrotation=15)
fig.savefig(F/'final_errors.png',dpi=160);plt.close(fig)
for mission in GOALS:
    fig,axes=plt.subplots(1,2,figsize=(11,4.2),layout='constrained')
    for mode in LABELS:
        s=next(s for s in trials if s['mission']==mission and s['mode']==mode and s['seed']==8621);rr=rows[s['name']];active=[r for r in rr if r['t']>=3];axes[0].plot([r['x'] for r in active],[r['y'] for r in active],color=COLORS[mode],label=LABELS[mode]);axes[1].plot([r['t']-3 for r in active],[r['goal_distance'] for r in active],color=COLORS[mode],label=LABELS[mode])
    result=json.loads((R/'results'/s['name']/'result.json').read_text());gx,gy=result['goal_xy'];axes[0].scatter([gx],[gy],marker='*',s=130,color='black');axes[0].add_patch(Circle((gx,gy),.25,fill=False,ls='--',color='#888'));axes[0].axis('equal');axes[0].set(xlabel='x [m]',ylabel='y [m]',title=GOALS[mission]+' · seed8621 물리 궤적');axes[0].legend(fontsize=8)
    axes[1].axhline(.25,ls='--',color='#888');axes[1].set(xlabel='목표 요청 후 시간 [s]',ylabel='목표 거리 [m]',title='원래 timeout·progress checker 유지');fig.savefig(F/(mission+'.png'),dpi=160);plt.close(fig)
fig,axes=plt.subplots(3,4,figsize=(15,9),layout='constrained')
for index,mode in enumerate(LABELS):
    s=next(s for s in trials if s['mode']==mode and s['mission']=='reverse_goal' and s['seed']==8621);rr=[r for r in rows[s['name']] if r['t']>=3];tt=[r['t']-3 for r in rr]
    for col,axis in enumerate(['vx','vy','wz']):
        axes[index,col].plot(tt,[r['applied_'+axis] for r in rr],label='적용 명령 u (점선)',color='#303b47',ls='--',lw=1.1);axes[index,col].plot(tt,[r[axis] for r in rr],label='몸통 구간 평균 v (실선)',color=COLORS[mode],lw=1.7);axes[index,col].set(title=LABELS[mode]+' · '+axis,ylabel='rad/s' if axis=='wz' else 'm/s',xlabel='목표 요청 후 [s]');axes[index,col].legend(fontsize=7)
    axes[index,3].plot(tt,[r['goal_distance'] for r in rr],color=COLORS[mode]);axes[index,3].axhline(.25,ls='--',color='#888');axes[index,3].set(title='목표 거리',ylabel='m',xlabel='목표 요청 후 [s]')
fig.savefig(F/'command_and_body_velocity.png',dpi=150);plt.close(fig)
fig,ax=plt.subplots(figsize=(10.5,4.2),layout='constrained');off=0;accuracy_agg={}
for mode in LABELS:
    subset=[a for a in accuracy if a['mode']==mode];accuracy_agg[mode]={}
    for label,color in [('follower','#687685'),('identified','#cd7044')]:
        vals=[w[label]['xy3_m'] for a in subset for w in a['windows']];per_trial=[quant([w[label]['xy3_m'] for w in a['windows']]) for a in subset if a['windows']]
        accuracy_agg[mode][label]=dict(n_windows=len(vals),n_trials=len(per_trial),total_trials=len(subset),omitted_trials=[a['trial'] for a in subset if not a['windows']],pooled_window_median=quant(vals),p90=quant(vals,.9),median=quant(per_trial),
            by_mission={mission:dict(trials=sum(bool(a['windows']) for a in subset if a['mission']==mission),windows=sum(len(a['windows']) for a in subset if a['mission']==mission)) for mission in GOALS})
        xx=off+(.18 if label=='identified' else -.18)
        if per_trial:ax.bar(xx,quant(per_trial),.32,color=color,label=label if off==0 else None)
        else:ax.text(xx,0,'NA',ha='center',va='bottom')
    off+=1
ax.set(xticks=[0,1,2],xticklabels=list(LABELS.values()),ylabel='실행별 3초 오차 median의 median [m]',title='실제 미래 입력 재예측 · 3초 연속 fresh 구간이 있는 실행만');ax.legend();fig.savefig(F/'closedloop_prediction.png',dpi=160);plt.close(fig)
(R/'results/model_accuracy_aggregate.json').write_text(json.dumps(accuracy_agg,indent=2),encoding='utf-8')
def table(headers,data):return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+html.escape(str(h))+'</th>' for h in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(v)+'</td>' for v in row)+'</tr>' for row in data)+'</tbody></table></div>'
aggregate_table=table(['목표','방식','기존 도달·정지 기준','그중 최종≤0.25m','최종 거리 median [범위] m','계산 median / p95 ms','후보 입력 유효 median','충돌 / 범위 초과 / 낙상'],[[GOALS[a['mission']],LABELS[a['mode']],f"{a['success']}/{a['n']}",f"{a['final_within_25']}/{a['n']}",f"{a['final_error_median']:.3f} [{a['final_error_min']:.3f}, {a['final_error_max']:.3f}]",f"{a['compute_median_ms']:.1f} / {a['compute_p95_ms']:.1f}",f"{a['input_valid_median']:.0f}/2000",f"{a['collision']} / {a['envelope']} / {a['fall']}"] for a in aggregates])
trial_table=table(['목표','방식','seed','판정','최종 거리 m','zero 후 최대 이동 m','강제정지 변화율 예외','원본'],[[GOALS[s['mission']],LABELS[s['mode']],s['seed'],s['verdict'],fmt(s['position_error_m']),fmt(s['maximum_final_zero_displacement_m']),s['emergency_or_terminal_rate_exceptions'],f'<a href="results/{s["name"]}/selection_audit.json">감사 JSON</a> · <a href="results/{s["name"]}/navigation.gif">주행 GIF</a>'] for s in trials])
prediction_table=table(['몸통 모델','holdout 3초 median / p90 m','실험 중 실제 입력 3초 median m (A / B / C)'],[[label,fmt(m['metrics']['holdout'][key]['horizons']['30']['xy_median_m'])+' / '+fmt(m['metrics']['holdout'][key]['horizons']['30']['xy_p90_m']),' / '.join(fmt(accuracy_agg[mode][short]['median']) for mode in LABELS)] for label,key,short in [('단순 follower','command_follower','follower'),('식별 NARX','identified','identified')]])
coverage_table=table(['방식','목표','포함 실행 / 전체','1초 간격 예측 창 수'],[[LABELS[mode],GOALS[mission],str(accuracy_agg[mode]['identified']['by_mission'][mission]['trials'])+'/'+str(sum(a['mode']==mode and a['mission']==mission for a in accuracy)),accuracy_agg[mode]['identified']['by_mission'][mission]['windows']] for mode in LABELS for mission in GOALS])
omitted=', '.join(a['trial'] for a in accuracy if not a['windows']) or '없음'
totalphysics=sum(s['physics_samples'] for s in trials);totalframes=sum(s['optimizer_frames'] for s in trials);emergency=sum(s['emergency_or_terminal_rate_exceptions'] for s in trials);guard=sum(s['guard_model_disagreement_frames'] for s in trials)
lead=' / '.join(GOALS[g]+': '+', '.join(('기존' if mode=='original' else '후보' if mode=='command' else '후보＋응답')+' '+str(next(a['success'] for a in aggregates if a['mission']==g and a['mode']==mode))+'/'+str(next(a['n'] for a in aggregates if a['mission']==g and a['mode']==mode)) for mode in LABELS) for g in GOALS)
body=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Go2 명령·몸통 응답 MPPI 비교 v10</title>
<style>body{{font:16px/1.75 'Malgun Gothic',sans-serif;max-width:1240px;margin:38px auto;padding:0 22px;color:#25353d;background:#fafbf9}}h1{{font-size:30px;line-height:1.4}}h2{{margin-top:2.2em;font-size:23px}}a{{color:#126e7a}}img{{max-width:100%;height:auto}}table{{width:100%;border-collapse:collapse;font-size:13px}}td,th{{border-bottom:1px solid #d9e0e0;padding:10px;text-align:left;vertical-align:top}}th{{background:#e9efed}}.scroll{{overflow-x:auto}}.lead{{border-left:5px solid #147e8c;background:#edf4f1;padding:15px 20px}}code{{font-size:.88em}}small,figcaption{{color:#596971}}figure{{margin:24px 0}}li{{margin:.4em 0}}</style>
<h1>명령 속도와 실제 몸통 속도를 분리한 Go2 MPPI 비교</h1><p>2026-12-12 · Isaac Sim 6.2.0 · 고정한 설정으로 새 seed 8621/8622/8623 · 본 평가 21회</p>
<div class="lead"><strong>예측 오차 개선과 실제 목표 도달을 분리해서 판단합니다.</strong><p>{html.escape(lead)}</p><p>goal-free holdout의 3초 예측 오차 중앙값은 단순 follower {m['metrics']['holdout']['command_follower']['horizons']['30']['xy_median_m']:.3f}m, 식별 모델 {m['metrics']['holdout']['identified']['horizons']['30']['xy_median_m']:.3f}m입니다. 이 수치만으로 후진 성공이나 실물 적용성을 주장하지 않습니다.</p></div>
<h2>어떻게 바꿨나</h2><p>기존은 후보 명령을 측정 속도에서 출발하는 가속도 제한 속도처럼 다뤘습니다. 개선형은 실제 적용 명령 <em>u</em>에서 후보를 만들고, 별도의 몸통 응답 <em>v</em>로 이동을 예측합니다. 미실행 u0는 직전 적용 명령이며, 미래 30구간은 u1…u29,u29입니다.</p>
<figure><img src="results/eval8621_identified_reverse_goal_baseline/scene.png"><figcaption>실제 Isaac Sim의 같은 방·의자 배치. 그림은 식별 응답 방식의 뒤0.9m, seed8621 도달 사례이며 모든 실행의 성공을 뜻하지 않습니다. <a href="results/eval8621_identified_reverse_goal_baseline/navigation.gif">이 사례의 실제 주행 GIF</a></figcaption></figure>
{table(['A: 기존＋공통 보호','B: 후보 개선','C: 후보＋응답 개선'],[['기존 iid Gaussian·가속도 예측·softmax 평균·SG 유지','직전 실제 u에서 변화율 제한, 지속 primitive450＋상관 Gaussian1550, 단순 follower 예측','B와 같은 후보·비용·제약, 6구간 history NARX로 몸통 응답 예측 및 guard']])}
<p>B/C는 변경된 혼합·상관·투영 proposal에 MPPI식 softmax를 적용합니다. gamma 항은 동일 점수로 유지했으며 원형 MPPI의 정확한 중요도 보정과 동등하다고 해석하지 않습니다. B→C는 예측과 출력 guard가 함께 달라집니다. 동일 후보의 다른 모델 비용·종점과 평균 후 실제 반환 계획의 다른 guard 판정도 기록했습니다.</p>
<p>후보2000은 슬롯 수입니다. 개선형의 지속 primitive450개는45종을10회 반복한 것으로, 투영 전 서로 다른 명령열 수는 최대1595개입니다. 반복은 혼합 제안분포의 가중 질량을 주며 독립 후보450개가 아닙니다. 고정 primitive가 가중치 대부분을 차지하면 Gaussian seed를 바꿔도 출력 차이가 작을 수 있습니다. <a href="results/proposal_analysis.json">primitive·순수후진 가중 질량과 비용 분해</a>를 실행별로 함께 제공합니다.</p>
<h2>같은 조건의 새 seed 결과</h2>{aggregate_table}<p>seed는 optimizer 잡음을 바꿉니다. 물리 파라미터를 랜덤화한 3대의 로봇 시험이 아닙니다. 뒤쪽은 조건당 3회, 옆쪽은 각 1회로 통계적 우월성을 판단하기에 작은 표본입니다.</p>
<figure><img src="figures/final_errors.png"><figcaption>각 점은 독립 실행의 정지 후 실제 목표 거리, 가로선은 중앙값입니다. 점선은 Nav2 목표 판정 반경 0.25m입니다.</figcaption></figure>
<figure><img src="figures/reverse_near.png"></figure><figure><img src="figures/reverse_goal.png"></figure><figure><img src="figures/lateral_goal.png"></figure>
<h2>명령과 몸통이 실제로 어떻게 달랐나</h2><figure><img src="figures/command_and_body_velocity.png"><figcaption>seed8621의 같은 뒤쪽 0.9m 목표. 적용 명령은 해당 구간에 실제 보낸 값이며 몸통 속도는 실제 pose 변위로 산출한 0.1초 평균입니다. 명령이 크더라도 몸통이 정체할 수 있습니다.</figcaption></figure>
<h2>예측 모델 검증과 주행 중 일반화</h2>{prediction_table}<figure><img src="figures/heldout_prediction.png"></figure><figure><img src="figures/closedloop_prediction.png"></figure>
{coverage_table}<p>주행 중 예측 표·그림은 각 실행의 오차 중앙값을 먼저 구한 뒤 실행들을 같은 가중으로 집계한 중앙값입니다. 3초 연속 fresh 관측이 있는 구간만 포함하므로 빠른 성공은 제외될 수 있습니다. 포함되지 않은 실행: <code>{html.escape(omitted)}</code>. 전체21회 일반화 성능으로 읽으면 안 되며, 방식 간에는 실제 입력·상태 분포도 다릅니다. 동일 창에서 follower와 식별 모델을 비교하는 용도입니다. JSON에는 실행별 수치와 window를 풀링한 집계도 별도로 제공합니다.</p>
<p>38개 goal-free episode, 총1149.1초/11491개 10Hz 관측을 수집했습니다(학습24·검증8·holdout6). 초기2초 이후의 완전한 6구간 history만 사용하고, 다음 명령으로 다음 상태를 예측합니다. 57→32→32→6 bounded NARX, 1단계 사전 학습 후 재귀 손실이며 실제 pose를 정답으로 사용했습니다. 모델 선택은 validation만 사용했고, holdout gate median≤0.10m/p90≤0.20m를 통과했습니다.</p>
<p>주행 후 예측 비교는 각 방식이 실제로 적용한 미래 명령을 두 모델에 똑같이 넣습니다. 미래 제어가 달라진 열린 계획과 실제 궤적을 비교해 모델 오차로 오인하지 않습니다. 주행 중 선택되는 지속 혼합 명령의 분포는 goal-free 평가 분포와 다르므로 holdout 정확도가 최적화 중 이용되는 모든 후보의 정확도를 보장하지 않습니다. 겹치는 window는 독립 표본 수로 해석하지 않고 episode/실행별 수치도 원본 JSON에 제공합니다.</p>
<h2>물리·동기화·계산 검증</h2><p>총 {totalframes:,}개 optimizer 호출과 {totalphysics:,}개 200Hz 물리 표본을 검증했습니다. ACK↔10Hz 수신 명령↔다음20개 물리 스텝의 실제 적용 입력↔몸통 pose/RPH↔raw 속도 및 최종 정지 tail을 연결했습니다. 중복 관측 재최적화 0회, 정상 명령 변화율 위반 0회입니다. 강제·응급·목표 종료 zero의 변화율 예외는 {emergency}회이며 표와 JSON에 포함했습니다. 두 모델의 최종 계획 guard 판정 차이는 총 {guard}프레임입니다.</p>
<p>전 방식의 한계는 전진0.30/후진0.15/횡0.20m/s, yaw0.70rad/s, 평면norm0.30m/s, 0.1초당 Δu=(0.06,0.04,0.15)입니다. 후보2000, horizon3초, temperature0.10, gamma0.015, 기존5개 critic과 가중치, 27개 물리 collider와3cm padding, progress0.15m/12초 및120초 budget을 유지했습니다. A guard의 마지막0.1초 연장은 보관된973개 기존 snapshot에서 출력 판정을 바꾸지 않았습니다.</p>
<p>전 후보의 입력 한계·변화율·비용 합·gamma 점수·softmax·가중평균을 재계산했고, SG·최종 투영·ACK·실제 적용을 검사했습니다. 몸통 예측의 전체30단계 수치 대조는 호출마다 층화한7개 후보와 별도의24개 Torch/C++ golden window에서 수행했습니다. 전 후보의 예측 배열은 모두 기록했지만 전 배열을 독립 재계산했다는 뜻은 아닙니다. 제시한 속도·변화율 한계는 명령 u의 한계이며 몸통의 순간 속도·가속도를 같은 값으로 강제한다는 뜻도 아닙니다.</p>
<p>목표 반경은 Nav2 0.25m이며 최종 heading은 자유입니다. 사후 도달 판정은 기존 안정화 조건(정지 중 목표 거리≤0.35m)과 겹침·전신 범위 초과·낙상 없음, zero 이후 최대 이동≤0.05m를 함께 적용합니다. 최종 거리 자체도 모두 표시해 반경 경계의 차이를 숨기지 않습니다.</p>
<p>뒤쪽 목표에 도달했다는 것은 목표가 출발 방향의 뒤에 있다는 뜻입니다. 회전 후 전진이나 횡이동도 허용하며, 순수 후진만으로 완주했다는 판정은 아닙니다. 실제 이동 방향은 몸통 속도 그림과 GIF·물리 궤적으로 확인할 수 있습니다.</p>
<p>계산 시간은 원시 배열 기록과 다른 모델의 그림자 평가를 포함한 optimizer 구간입니다. A는 다른 bank 모델 평가가 없고 B/C는 있어 전체 비용을 순수 알고리즘 속도 비교로 해석하면 안 됩니다. JSON의 primary_generate_ms는 주 후보 생성·예측만의 보조 지표입니다. 시뮬레이션 물리는 계산 중 정지하므로 10Hz 실시간 운용을 입증한 결과가 아닙니다.</p>
<h2>개발 검증과 기록의 보존</h2><p>개발 seed8530은 본 평가에서 제외했습니다. 동일 호출 안의 주 평가→그림자 평가→복원 후 주 평가139프레임에서 비용이 정확히 일치했습니다. C++/Torch 층화30단계 예측 최대 상태 차이는2.12e−7이며, 명령 덮어쓰기·offset·history·좌표·Gaussian 분기·잡음 소스 오류6개와 실행 계측 오류4개를 실제 검증기로 거부했습니다.</p>
<p>holdout 확장 준비 코드의 변수 이름 충돌로 처음36개만 평가된 시도와, 별도 실행 간 경로가 달라 그림자 효과를 격리하지 못한 시도도 보존했습니다. 학습·validation·하이퍼파라미터를 그대로 둔38개 재실행 모델의 JSON 해시는 첫 학습과 같습니다. 기존 v8/v9 제어기·결과는 변경하지 않았습니다.</p>
<h2>실행별 원본</h2>{trial_table}
<h2>재현과 근거</h2><ul><li><a href="README_ko.txt">빠른 안내·실행 방법</a> · <a href="DESIGN_ko.md">설계·비교 범위</a> · <a href="protocol.json">동결된21개 조건과 해시</a></li><li><a href="results/trial_metrics.csv">실행별 CSV</a> · <a href="results/summary.json">집계와 원시 수치</a> · <a href="results/actual_input_model_accuracy.json">실제 입력 재예측</a></li><li><a href="model_validation.json">학습·holdout 평가</a> · <a href="data_protocol.json">goal-free 입력 계획</a> · <a href="evidence/data_audit.json">실제 pose 독립 검사</a></li><li><a href="evidence/design_review.json">독립 설계·구현 재검토</a> · <a href="evidence/command_mutations.json">C++ 오류 주입</a> · <a href="evidence/execution_audit_mutations.json">실제 적용·정지 감사 오류 주입</a> · <a href="evidence/critic_shadow_parity.json">같은 snapshot 비용 불변</a></li><li><a href="evidence/image_source_parity.json">이미지 전체 소스 대조</a> · <a href="controller_contract.json">공통 제약 원본</a> · <a href="instrumented/optimizer.cpp">실제 컴파일한 optimizer</a> · <a href="selection_runtime.hpp">공통 최종 보호</a></li></ul>
<p><small>범위: 정적 방, 정확한 시뮬레이터 위치·raycast 관측, 기존 NVIDIA Go2 보행 policy. <a href="evidence/plant_environment.json">외부 SDK spec·정책 해시 참조·실제 collider 근거</a>를 보존했으며 C 설치본과 원격 asset 트리 전체를 별도로 동결한 것은 아닙니다. 센서 잡음·SLAM·실물 SPORT 저속 응답·실물 안전성 및 전반적인 MPPI 이론 한계로 일반화하지 않습니다.</small></p></html>'''
(R/'report.html').write_text(body,encoding='utf-8')
print('REPORT_V10_CREATED',len(trials),totalframes,totalphysics)
print(json.dumps(aggregates,ensure_ascii=False,indent=2))
