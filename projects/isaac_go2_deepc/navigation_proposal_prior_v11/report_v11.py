"""Report only after all frozen native outcomes and secondary analyses exist."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import json,csv,html,math
from trace_io import np
from analyze import read_rows
os.environ['MPLCONFIGDIR']=str(Path(__file__).resolve().parent/'work/matplotlib')
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
plt.rcParams['font.family']='Malgun Gothic';plt.rcParams['axes.unicode_minus']=False
R=Path(__file__).resolve().parent;F=R/'figures';F.mkdir(exist_ok=True);p=json.loads((R/'protocol.json').read_text())
MODES=['original','identified','prior'];LABEL={'original':'기존 MPPI','identified':'새 후보＋기존 교차항','prior':'새 후보＋critic-only'};COLOR={'original':'#687685','identified':'#ca7048','prior':'#13828b'};GOAL={'reverse_near':'뒤쪽 0.45m','reverse_goal':'뒤쪽 0.9m','lateral_goal':'옆쪽 1m'}
stagnation={a['trial']:a for a in json.loads((R/'results/stagnation.json').read_text())['trials']};scores=json.loads((R/'results/score_diagnostics.json').read_text());assert scores['actual_settings_match_effective_yaml']
score_by={a['trial']:a for a in scores['trials']};trials=[];raw={};ff={}
for t in p['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";folder=R/'results'/name;a=json.loads((folder/'selection_audit.json').read_text());s=a['summary'];result=json.loads((folder/'result.json').read_text());assert result['goal_time']==3.0
    v=stagnation[name];s.update(name=name,mode=t['mode'],seed=t['seed'],mission=t['mission'],success=s['verdict']=='arrived',strict25=s['verdict']=='arrived' and s['position_error_m']<=.25,
        progress_stall_s=v['progress_stall_s'],translation_stall_s=v['translation_stall_s'],longest_translation_stall_s=v['longest_translation_stall_s'],first_body_reverse_onset_s=v['first_body_reverse_onset_s'],
        eligible_stall_blocks=sum(b['active'] and b['command_active_fraction']>=.8 for b in v['blocks']))
    trials.append(s);raw[name]=read_rows(folder/'trace.csv');ff[name]=a['frames']
assert len(trials)==21 and len(stagnation)==21 and len(score_by)==14
expected_names={s['name'] for s in trials};expected_score_names={s['name'] for s in trials if s['mode']!='original'}
assert len(scores['trials'])==14 and set(score_by)==expected_score_names
def q(values,quantile=.5):return float(np.quantile(values,quantile)) if len(values) else None
def number(value,digits=3):return 'NA' if value is None else f'{value:.{digits}f}'
agg=[]
for mission in GOAL:
    for mode in MODES:
        group=[s for s in trials if s['mission']==mission and s['mode']==mode];frames=[f for s in group for f in ff[s['name']]]
        agg.append(dict(mission=mission,mode=mode,n=len(group),success=sum(s['success'] for s in group),strict25=sum(s['strict25'] for s in group),
            final_error_median=q([s['position_error_m'] for s in group]),final_error_min=min(s['position_error_m'] for s in group),final_error_max=max(s['position_error_m'] for s in group),
            progress_stall_median_s=q([s['progress_stall_s'] for s in group]),translation_stall_median_s=q([s['translation_stall_s'] for s in group]),
            median_compute_ms=q([f['compute_ms'] for f in frames]),p95_compute_ms=q([f['compute_ms'] for f in frames],.95),median_primary_generate_ms=q([f['primary_generate_ms'] for f in frames]),
            normal_rate=sum(s['normal_rate_violation_samples'] for s in group),emergency_rate=sum(s['emergency_or_terminal_rate_exceptions'] for s in group),
            collision=sum(s['footprint_overlap_physics_samples'] for s in group),envelope=sum(s['envelope_violation_physics_samples'] for s in group),fall=sum(s['fallen_physics_samples'] for s in group),
            optimizer_frames=len(frames),physics_samples=sum(s['physics_samples'] for s in group)))
near=next(a for a in agg if a['mission']=='reverse_near' and a['mode']=='prior');stable_near=near['n']==3 and near['success']==3 and near['strict25']==3
(R/'results/summary.json').write_text(json.dumps(dict(trials=trials,aggregates=agg,stable_near_resolution=stable_near),indent=2),encoding='utf-8')
fields=['name','mode','mission','seed','verdict','success','strict25','position_error_m','navigation_elapsed_s','progress_stall_s','translation_stall_s','eligible_stall_blocks','longest_translation_stall_s','first_body_reverse_onset_s','maximum_final_zero_displacement_m','footprint_overlap_physics_samples','envelope_violation_physics_samples','fallen_physics_samples','median_compute_ms','p95_compute_ms','normal_rate_violation_samples','emergency_or_terminal_rate_exceptions']
with (R/'results/trial_metrics.csv').open('w',newline='',encoding='utf-8-sig') as f:w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(trials)
# Same physical interval: applied command is plotted against ended body interval.
fig,axes=plt.subplots(3,3,figsize=(14,9),layout='constrained',sharey=True)
for i,mode in enumerate(MODES):
    for j,seed in enumerate(p['held_out_seeds']):
        s=next(s for s in trials if s['mode']==mode and s['mission']=='reverse_near' and s['seed']==seed);rr=[r for r in raw[s['name']] if r['t']>=3];tt=[r['t']-3 for r in rr];ax=axes[i,j]
        ax.plot(tt,[r['applied_vx'] for r in rr],ls='--',color='#303b47',lw=1.1,label='적용 명령 u');ax.plot(tt,[r['vx'] for r in rr],color=COLOR[mode],lw=1.7,label='몸통 평균 v')
        for b in stagnation[s['name']]['blocks']:
            if b['translation_stall']:ax.axvspan(b['start_s'],b['end_s'],color='#d94b48',alpha=.12)
        ax.set(title=LABEL[mode]+f' · seed{seed}',xlabel='목표 요청 후 [s]',ylabel='vx [m/s]');ax.legend(fontsize=8)
fig.savefig(F/'near_command_body.png',dpi=150);plt.close(fig)
fig,axes=plt.subplots(1,3,figsize=(13,4),layout='constrained',sharey=True)
for ax,seed in zip(axes,p['held_out_seeds']):
    for mode in MODES:
        s=next(s for s in trials if s['mode']==mode and s['mission']=='reverse_near' and s['seed']==seed);rr=[r for r in raw[s['name']] if r['t']>=3];ax.plot([r['t']-3 for r in rr],[r['goal_distance'] for r in rr],color=COLOR[mode],label=LABEL[mode])
    ax.axhline(.25,color='#888',ls='--');ax.set(title=f'뒤0.45m · seed{seed}',xlabel='목표 요청 후 [s]',ylabel='목표 거리 [m]');ax.legend(fontsize=7)
fig.savefig(F/'near_goal_error.png',dpi=160);plt.close(fig)
fig,axes=plt.subplots(1,3,figsize=(12,4),layout='constrained')
for ax,(mission,title) in zip(axes,GOAL.items()):
    for i,mode in enumerate(MODES):
        vals=[s['position_error_m'] for s in trials if s['mission']==mission and s['mode']==mode];ax.scatter([i]*len(vals),vals,color=COLOR[mode],s=50);ax.plot([i-.15,i+.15],[q(vals)]*2,color=COLOR[mode],lw=3)
    ax.axhline(.25,color='#888',ls='--');ax.set(xticks=[0,1,2],xticklabels=['기존','옛 교차항','critic-only'],ylabel='정지 후 목표 거리 [m]',title=title)
fig.savefig(F/'final_error.png',dpi=160);plt.close(fig)
# Compare score policy on the SAME saved NN candidate bank, without executing it.
case=score_by['eval8731_prior_reverse_near_baseline'];fig,axes=plt.subplots(1,2,figsize=(11.5,4),layout='constrained')
for label,color,field in [('옛 교차항','#ca7048','pure_reverse_legacy_rank'),('critic-only','#13828b','pure_reverse_critic_rank')]:axes[0].plot([f['t']-3 for f in case['frames']],[f[field] for f in case['frames']],color=color,label=label)
axes[0].set(yscale='log',xlabel='목표 요청 후 [s]',ylabel='후진목표 후보 #20의 순위 (1이 최상)',title='같은 bank · 순위 변화');axes[0].legend()
for label,color,field in [('옛 교차항','#ca7048','pure_reverse_mass_legacy'),('critic-only','#13828b','pure_reverse_mass_critic')]:axes[1].plot([f['t']-3 for f in case['frames']],[f[field] for f in case['frames']],color=color,label=label)
axes[1].set(xlabel='목표 요청 후 [s]',ylabel='같은 후진목표10슬롯 가중치 합',title='순위 변화와 실제 이동은 별도');axes[1].legend();fig.savefig(F/'same_bank_score.png',dpi=160);plt.close(fig)
# Actual-input model diagnostics: equal-trial medians and explicit coverage.
accuracy=json.loads((R/'results/actual_input_model_accuracy.json').read_text());coverage=[];prediction=[]
assert len(accuracy)==21 and {a['trial'] for a in accuracy}==expected_names
for mode in MODES:
    group=[a for a in accuracy if a['mode']==mode]
    for mission in GOAL:
        subset=[a for a in group if a['mission']==mission];coverage.append([LABEL[mode],GOAL[mission],str(sum(bool(a['windows']) for a in subset))+'/'+str(len(subset)),sum(len(a['windows']) for a in subset)])
    pred={}
    for label in ['follower','identified']:
        per=[q([w[label]['xy3_m'] for w in a['windows']]) for a in group if a['windows']];pred[label]=dict(median=q(per),included_trials=len(per),windows=sum(len(a['windows']) for a in group))
    prediction.append(dict(mode=mode,models=pred,omitted=[a['trial'] for a in group if not a['windows']]))
(R/'results/prediction_coverage.json').write_text(json.dumps(prediction,indent=2),encoding='utf-8')
def table(headers,data):return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+html.escape(str(h))+'</th>' for h in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(v)+'</td>' for v in row)+'</tr>' for row in data)+'</tbody></table></div>'
main_table=table(['목표','방식','기존 도달·정지','그중 최종≤.25m','최종 거리 median [범위] m','진행 정체 / 이동 정체 median s','계산 median / p95 ms'],[[GOAL[a['mission']],LABEL[a['mode']],f"{a['success']}/{a['n']}",f"{a['strict25']}/{a['n']}",f"{a['final_error_median']:.3f} [{a['final_error_min']:.3f},{a['final_error_max']:.3f}]",f"{a['progress_stall_median_s']:.0f} / {a['translation_stall_median_s']:.0f}",f"{a['median_compute_ms']:.1f} / {a['p95_compute_ms']:.1f}"] for a in agg])
rows_table=table(['목표','방식','seed','판정','최종 m','진행부족/몸통정체 s','유효1초 구간','정지 최대이동 m','기록'],[[GOAL[s['mission']],LABEL[s['mode']],s['seed'],s['verdict'],number(s['position_error_m']),f"{s['progress_stall_s']}/{s['translation_stall_s']}",s['eligible_stall_blocks'],number(s['maximum_final_zero_displacement_m']),f'<a href="results/{s["name"]}/selection_audit.json">감사</a> · <a href="results/{s["name"]}/navigation.gif">GIF</a>'] for s in trials])
nearclaim='사전 선언한 근거리 안정적 해소 기준을 통과했습니다.' if stable_near else '사전 선언한 근거리 안정적 해소 기준을 통과하지 못했습니다.'
totalframes=sum(s['optimizer_frames'] for s in trials);physics=sum(s['physics_samples'] for s in trials);exceptions=sum(s['emergency_or_terminal_rate_exceptions'] for s in trials)
normal=sum(s['normal_rate_violation_samples'] for s in trials);coll=sum(s['footprint_overlap_physics_samples'] for s in trials);envelope=sum(s['envelope_violation_physics_samples'] for s in trials);fall=sum(s['fallen_physics_samples'] for s in trials)
lead=' / '.join(GOAL[g]+': '+', '.join(LABEL[a['mode']]+f" {a['success']}/{a['n']}" for a in agg if a['mission']==g) for g in GOAL)
text=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Go2 새 후보 prior·γ 교차항 비교 v11</title>
<style>body{{font:16px/1.75 'Malgun Gothic',sans-serif;max-width:1250px;margin:38px auto;padding:0 24px;background:#fafbf9;color:#24343c}}h1{{font-size:30px;line-height:1.4}}h2{{margin-top:2.2em}}table{{width:100%;border-collapse:collapse;font-size:13px}}td,th{{padding:10px;border-bottom:1px solid #d7dfde;text-align:left;vertical-align:top}}th{{background:#e9efec}}.scroll{{overflow-x:auto}}img{{max-width:100%;height:auto}}a{{color:#126e7a}}.lead{{padding:15px 20px;border-left:5px solid #13828b;background:#edf4f0}}figure{{margin:25px 0}}figcaption,small{{color:#596971}}code{{font-size:.88em}}</style>
<h1>새 후보 prior에 맞춘 교차항 변경과 근거리 정체 재검증</h1><p>2026-12-12 · 실제 Isaac Sim 6.2.0 Go2 · 새 seed8731/8732/8733 · 본평가21회</p>
<div class="lead"><strong>{nearclaim}</strong><p>{html.escape(lead)}</p><p>기존 교차항을 제거한 점수 변경과 실제 몸통 이동·목표 도달은 따로 검증했습니다. 기존·수정 전·수정 후를 같은 제약과 새 seed에서 함께 실행했습니다.</p></div>
<h2>무엇을 수정했나</h2><p>450개 지속 primitive(45종×10중복)와1550개 상관 Gaussian을 투영한 후보는 원형 iid Gaussian과 다릅니다. 새 방식은 현재2000개 후보 <em>슬롯</em>의 기준확률 q_i=1/2000을 명시하고, <code>min Σw_i J_i + T Σw_i log(w_i/q_i)</code>를 사용합니다. T=.1, J_i는 기존5critic 합이며 해는 <code>w_i ∝ q_i exp(-J_i/T)</code>입니다.</p>
<p>uniform slot prior이므로 수치적으로 기존 교차항을 제거한 <strong>critic-only softmax</strong>와 같습니다. 원형 연속 Gaussian 목표의 정확한 중요도 보정으로 설명하지 않습니다. 원형과같은목적의불편추정량을만든것이아니라현재bank를기준으로목적을다시정의한것입니다. primitive 중복의 질량과 투영 원자를 그대로 유지한 유한 후보 목적이며, 가중치 최적성이 평균·SG·투영·guard 뒤 행동의 최적성이나 도달을 보장하지 않습니다. 원형과 수정 전은γ=.015를 유지하고 새 방식만 그 교차항을 사용하지 않습니다. 새입력L2비용·목표가중치·학습은 추가하지 않았습니다.</p>
{table(['기존 MPPI','새 후보＋기존 교차항','새 후보＋critic-only'],[['raw0/body0, 원형Gaussian·원형교차항','raw2/body2, v10의 같은 후보·NARX·교차항','raw3/body2, 바로옆과 같은 후보·NARX, 교차항 제거']])}
<p>후보·NARX weights·명령/몸통 속도 의미·실제 history·5critic와가중치·T·SG·충돌guard·모든 입력 한계가 v10과 같습니다. score block을 제외하면 optimizer 소스도 v10과 정확히 같습니다. <a href="evidence/source_scope_audit.json">변경 범위·동일 YAML 증거</a> · <a href="DESIGN_ko.md">수학·설계·사전 기준</a> · <a href="../navigation_command_model_v10/report.html">이전 v10</a></p>
<figure><img src="results/eval8731_prior_reverse_near_baseline/scene.png"><figcaption>같은 방·의자 배치의 실제 렌더링: 수정형,근거리,seed8731. 이번비교는입구부근의짧은뒤/옆목표이며방전체우회시험은아닙니다. 모든 실행의 성공을 뜻하는 대표 그림이 아닙니다. <a href="results/eval8731_prior_reverse_near_baseline/navigation.gif">실제 주행 GIF</a></figcaption></figure>
<h2>같은 조건의21회 결과</h2>{main_table}<figure><img src="figures/final_error.png"></figure>
<p>기존 도달·정지 기준은 Nav2 목표반경.25m, heading자유, 사후 안정화 목표거리≤.35m, 최종zero 이후 최대이동≤.05m, 겹침·전신범위초과·낙상없음입니다. 최종 시점의 목표 거리≤.25m인 횟수는 별도 부분집합으로 표시합니다. 이는 정지 구간 전체에서25cm안쪽이었다는 검사는 아닙니다. 뒤쪽 목표도 회전후전진·횡이동을 허용하므로 순수 후진 완주와 동일하지 않습니다. 뒤 목표 각3회·옆 목표 각1회로, 물리 환경 일반화나 통계적 우월성을 주장하지 않습니다.</p>
<h2>가까운 뒤쪽 목표의 정체가 해소됐나</h2><figure><img src="figures/near_goal_error.png"></figure><figure><img src="figures/near_command_body.png"><figcaption>같은 끝난0.1초 구간의 실제 적용 명령(점선)과 몸통 vx(실선). 붉은 구간은 몸통 이동 정체로 판정된 완전1초 구간입니다. vx는 후진 성분이며 정체 판정 자체는 실제 평면 속도 norm을 사용합니다.</figcaption></figure>
<p>정체 기준은 결과를 보기 전에 동결했습니다. 비중첩1초 구간에서 각 실제 적용 명령을 만든 이전행 source ACK가 모두fresh0이고 목표 밖이며,80% 이상 표본의 적용 평면명령norm≥.03m/s인 구간만 셉니다. 목표 거리 감소<.02m면 진행 정체, 그중 실제 평균 평면 속도<.01m/s면 이동 정체입니다. 이시간은명령이있는데도이동하지않는구간에한정되며,계획기가명령을거의내지않는정지는제외됩니다. 유효 구간 수를 같이 표시하며, 짧아 완전한 구간이 없는 경우0초를 정체 부재의 증명으로 해석하지 않습니다. 회전·횡이동으로 이동하면서 목표가 가까워지지 않는 경우와 몸통이 거의 움직이지 않는 경우를 구분합니다.</p>
<p>근거리 안정적 해소는 수정형3회 모두 기존 도달·정지 기준과 최종시점≤.25m를 만족할 때만 통과로 정한 운영상 재현 기준입니다. 수학적 안정성 증명이나 전 구간에 정체가 없었다는 판정이 아닙니다. 결과: <strong>{nearclaim}</strong></p>
<h2>같은 후보에서 점수 변화는 실제로 적용됐나</h2><figure><img src="figures/same_bank_score.png"></figure><p>그래프는 수정형seed8731근거리의 각 실제 관측에서 같은 NN후보bank를 두 점수 정책으로 재평가한 것입니다. 후보#20의목표명령은(-.15,0,0)이며앞부분은직전명령에서변화율제한으로전환하므로처음부터모든단계가순수후진인뜻은아닙니다. 최소후보순위·가중질량의 변화는 확인할 수 있지만, 대안의 폐루프 미래 궤적을 실제로 시험한 결과는 아닙니다. 별도 수정전·후 폐루프 실행은 첫 출력부터 상태·nominal이 달라지므로 항상 동일bank라고 주장하지 않습니다.</p>
<p>실제 빌드의 모든prior 프레임에서 최종비용이 저장critic_base와bit일치하고,기존두방식은legacy비용과bit일치함을 검사했습니다. 같은bank의두정책비용과실제가중치,재계산한대안가중질량,SG/투영전후입력·실제ACK를보존했습니다. 오프라인 대안 입력은 최종모델guard전값이며 실제적용으로표현하지않습니다.</p>
<h2>고정 응답 모델의 추가 진단</h2>{table(['방식','단순follower 3초오차','같은NARX 3초오차','포함실행','예측창'],[[LABEL[a['mode']],number(a['models']['follower']['median']),number(a['models']['identified']['median']),str(a['models']['identified']['included_trials'])+'/7',a['models']['identified']['windows']] for a in prediction])}
<p>실제 미래 적용 입력으로 재예측하고 실제pose를 정답으로 사용합니다. 각 실행의 오차 중앙값을 먼저 구한 뒤 실행별 같은 가중으로 중앙값을 집계했습니다. 3초연속fresh구간만 포함하므로 빠른 성공은 빠질 수 있습니다. 전체21회의 일반화 정확도나 방식간 동일상태 예측순위로 읽으면 안 됩니다. 제외실행과목표별포함수는 <a href="results/prediction_coverage.json">coverage JSON</a> 및 아래 표에 있습니다.</p>{table(['방식','목표','포함실행/전체','예측창'],coverage)}
<h2>제약·계측·계산 시간</h2><p>총 {totalframes:,}개 optimizer호출·{physics:,}개200Hz물리표본을 검사했습니다. 충돌{coll},전신범위초과{envelope},낙상{fall},정상명령변화율위반{normal}회입니다. 응급·종료zero의변화율예외{exceptions}회는 숨기지 않고 CSV/감사JSON에 포함했습니다. ACK↔수신명령↔다음20physics입력↔실제pose/RPH↔raw속도/history↔정지tail을 대조했습니다. 여기서적용명령은SDK보행정책에보낸속도목표이며,실제몸통속도나관절토크가아닙니다.</p>
<p>속도 명령은 전진.30/후진.15/횡.20m/s,yaw.70rad/s,평면norm.30m/s,Δu=(.06,.04,.15)/.1s,3초horizon,2000슬롯,27collider와3cm pad,progress.15m/12초,120초budget을 유지했습니다. 몸통 순간 속도/가속도를 이 명령 한계로 강제한다는 뜻은 아닙니다. live metadata의T·γ·표준편차·속도/가속도설정을 실제YAML과도 별도대조했습니다.</p>
<p>계산시간은 원시배열기록·모델그림자 평가를포함합니다. NARX 두방식은동일진단예산이지만원형은같은NNbank그림자가없습니다. primary_generate_ms도JSON에제공합니다. 물리는 계산중정지하므로10Hz실시간운용검증이아닙니다. seed는optimizer잡음만바꾸며물리파라미터는고정입니다.</p>
<h2>실행별 기록</h2>{rows_table}
<h2>재현·근거</h2><ul><li><a href="README_ko.txt">빠른 안내</a> · <a href="protocol.json">동결된일정·소스·이미지·지표기준</a> · <a href="results/trial_metrics.csv">CSV</a> · <a href="results/summary.json">집계JSON</a></li><li><a href="results/stagnation.json">1초구간별정체판정</a> · <a href="results/score_diagnostics.json">동일bank비용·가중치·대안입력</a> · <a href="results/actual_input_model_accuracy.json">실제입력예측오차</a></li><li><a href="evidence/design_review.json">독립검토</a> · <a href="evidence/score_mutations.json">C++수기·mutation</a> · <a href="evidence/same_snapshot_policy_audit.json">같은스냅샷·감사mutation</a> · <a href="evidence/stall_boundary_checks.json">정체sourceACK·경계검사</a></li><li><a href="evidence/image_source_parity.json">실제이미지전체소스대조</a> · <a href="response_model.json">그대로사용한NARX</a> · <a href="instrumented/optimizer.cpp">실제optimizer</a> · <a href="proposal_score.hpp">점수규칙</a></li></ul>
<p><small>정적 방·정확한시뮬레이터위치/raycast·NVIDIA Go2 policy 조건입니다. 실물Go2·SPORT·SLAM/잡음·실시간·보편적인MPPI불가능성으로일반화하지않습니다. 개발8650은본평가에서분리했으며,모델재학습·목표비용재튜닝은하지않았습니다.</small></p></html>'''
(R/'report.html').write_text(text,encoding='utf-8');print('REPORT_V11_CREATED',len(trials),totalframes,physics,stable_near)
print(json.dumps(agg,ensure_ascii=False,indent=2))
