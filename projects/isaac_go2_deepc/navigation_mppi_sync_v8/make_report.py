"""Build a Korean, evidence-linked report only from independently verified trials."""
from pathlib import Path
import json,html,csv,math,statistics
from collections import Counter
from trace_io import np
from analyze import read_rows
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
plt.rcParams['font.family']='Malgun Gothic'
plt.rcParams['axes.unicode_minus']=False
HERE=Path(__file__).resolve().parent;FIG=HERE/'figures';FIG.mkdir(exist_ok=True)
NAMES={'original':'기존 MPPI＋공통 보호','mean':'유효 후보 가중평균','best':'유효 최저비용 후보'}
COLORS={'original':'#596b85','mean':'#d58a27','best':'#167c79'}
MISSIONS={'reverse_near':'뒤 0.45m','reverse_goal':'뒤 0.90m','lateral_goal':'옆 1m (회귀 검사)'}
protocol=json.loads((HERE/'protocol.json').read_text());audits=[]
for t in protocol['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}"
    a=json.loads((HERE/'results'/name/'selection_audit.json').read_text());a['cohort']=t['cohort'];audits.append(a)
summaries=[a['summary'] for a in audits]
frames=[m for a in audits for m in a['frames']]
def med_range(values,digits=3):
    return f'{statistics.median(values):.{digits}f} [{min(values):.{digits}f}–{max(values):.{digits}f}]'
def link(path,title):return f'<a href="{html.escape(path,quote=True)}">{html.escape(title)}</a>'
def table(headers,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+h+'</th>' for h in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(c)+'</td>' for c in row)+'</tr>' for row in rows)+'</tbody></table></div>'
grouped=[];rows=[]
for mission in MISSIONS:
    for mode in NAMES:
        group=[a for a in audits if a['summary']['mission']==mission and a['summary']['mode']==mode]
        if not group:continue
        ss=[a['summary'] for a in group];ff=[f for a in group for f in a['frames']];eligible=[f for f in ff if f['valid']>0]
        exposed=sum(np.linalg.norm(np.array(f['final'][1])-f['final'][2])>1e-4 for f in eligible)
        old=sum(s['arrival_with_original_stopping_definition'] for s in ss);strict=sum(s['verdict']=='arrived' for s in ss)
        g=dict(mission=mission,mode=mode,trials=len(ss),arrived=strict,old_arrived=old,optimizer_frames=len(ff),
            zero_candidate_frames=sum(f['valid']==0 for f in ff),eligible_frames=len(eligible),mean_best_different_frames=int(exposed),
            position_error_m=[s['position_error_m'] for s in ss],rate_violations=sum(s['total_rate_violation_samples'] for s in ss),
            normal_rate_violations=sum(s['normal_rate_violation_samples'] for s in ss),
            collision_samples=sum(s['footprint_overlap_physics_samples'] for s in ss),
            envelope_samples=sum(s['envelope_violation_physics_samples'] for s in ss),
            zero_candidate_fraction=sum(f['valid']==0 for f in ff)/len(ff),
            median_valid_candidates=float(np.median([f['valid'] for f in ff])),
            compute_median_ms=float(np.median([f['compute_ms'] for f in ff])),compute_p95_ms=float(np.percentile([f['compute_ms'] for f in ff],95)))
        grouped.append(g)
        rows.append([MISSIONS[mission],NAMES[mode],f'{strict}/{len(ss)} ({old}/{len(ss)})',med_range(g['position_error_m']),
            f"{100*g['zero_candidate_fraction']:.1f}%",f"{g['median_valid_candidates']:.0f}",g['rate_violations'],
            f"{g['collision_samples']}/{g['envelope_samples']}"])

for mission in MISSIONS:
    group=[a for a in audits if a['summary']['mission']==mission]
    if not group:continue
    fig,axes=plt.subplots(1,3,figsize=(15,4.5),layout='constrained')
    for a in group:
        s=a['summary'];r=read_rows(HERE/'results'/s['directory']/'trace.csv');mode=s['mode'];color=COLORS[mode]
        label=NAMES[mode]+' / '+str(s['seed'])
        axes[0].plot([x['x'] for x in r],[x['y'] for x in r],color=color,alpha=.75,label=label)
        t0=json.loads((HERE/'results'/s['directory']/'result.json').read_text())['goal_time']
        active=[x for x in r if x['t']>=t0]
        axes[1].plot([x['t']-t0 for x in active],[x['goal_distance'] for x in active],color=color,alpha=.75)
        axes[2].plot([x['t']-t0 for x in active],[x['command_vx'] for x in active],color=color,alpha=.7)
    result=json.loads((HERE/'results'/group[0]['summary']['directory']/'result.json').read_text());goal=result['goal_xy']
    axes[0].scatter(*goal,marker='*',s=100,c='black',label='목표');axes[0].set_aspect('equal',adjustable='datalim')
    axes[0].set(xlabel='x [m]',ylabel='y [m]',title='물리 주행 궤적');axes[0].legend(fontsize=6)
    axes[1].axhline(.25,color='black',linestyle=':',linewidth=1,label='Nav2 0.25m');axes[1].axhline(.35,color='gray',linestyle='--',linewidth=1)
    axes[1].set(xlabel='목표 요청 후 시뮬레이션 시간 [s]',ylabel='목표 거리 [m]',title='목표 접근 (실패는 실패 시점까지)')
    axes[2].set(xlabel='목표 요청 후 시뮬레이션 시간 [s]',ylabel='전후 입력 vx [m/s]',title='적용 예정 입력: 음수가 후진')
    for axis in axes:axis.grid(alpha=.2)
    fig.suptitle(MISSIONS[mission]);fig.savefig(FIG/(mission+'.png'),dpi=150);plt.close(fig)

rear=[s for s in summaries if s['mission'].startswith('reverse')]
overall={mode:dict(arrived=sum(s['verdict']=='arrived' for s in rear if s['mode']==mode),trials=sum(s['mode']==mode for s in rear)) for mode in NAMES}
statement='뒤쪽 목표의 엄격 도착: '+', '.join(f"{NAMES[m]} {overall[m]['arrived']}/{overall[m]['trials']}" for m in NAMES)+'.'
zero=sum(f['valid']==0 for f in frames);eligible=[f for f in frames if f['valid']>0]
different=sum(np.linalg.norm(np.array(f['final'][1])-f['final'][2])>1e-4 for f in eligible)
collision=sum(s['footprint_overlap_physics_samples'] for s in summaries);envelope=sum(s['envelope_violation_physics_samples'] for s in summaries)
rates=sum(s['total_rate_violation_samples'] for s in summaries)
first_noise={}
for a in audits:
    s=a['summary'];first_noise.setdefault(s['seed'],[]).append(a['frames'][0]['noise_hash'])
noise_consistent=all(len({tuple(x) for x in hashes})==1 for hashes in first_noise.values())
assert noise_consistent,'First Gaussian bank differs at same seed'
assert all(s['duplicate_optimizer_frames']==0 for s in summaries)
details=[]
for s in summaries:
    name=s['directory'];audit=link('results/'+name+'/selection_audit.json','독립 검증');trace=link('results/'+name+'/trace.csv','10Hz 입력');phys=link('results/'+name+'/physics_trace.csv','200Hz 물리')
    details.append([MISSIONS[s['mission']],NAMES[s['mode']],s['seed'],s['verdict'],f"{s['navigation_elapsed_s']:.1f}",f"{s['position_error_m']:.3f}",
        f"{s['maximum_final_zero_displacement_m']*100:.2f}",s['total_rate_violation_samples'],audit+' · '+trace+' · '+phys])
exposure=[]
for g in grouped:
    exposure.append([MISSIONS[g['mission']],NAMES[g['mode']],g['eligible_frames'],g['mean_best_different_frames'],g['optimizer_frames'],
        f"{g['compute_median_ms']:.2f} / {g['compute_p95_ms']:.2f}"])
mask_rows=[]
for mode in NAMES:
    ff=[f for a in audits if a['summary']['mode']==mode for f in a['frames']]
    mask_rows.append([NAMES[mode]]+[f"{np.median([f['mask_diagnostics'][k] for f in ff]):.0f}" for k in ['component_caps','planar_norm','first_rate','future_rate','caps_norm','caps_norm_first_rate','all_input']])
images=''.join(f'<figure><img src="figures/{m}.png" alt="{MISSIONS[m]} 비교"><figcaption>{MISSIONS[m]}: 새 seed의 모든 실행. 경로·시간·명령을 함께 표시.</figcaption></figure>' for m in MISSIONS)
snapshots=''
for mode in NAMES:
    a=next(a for a in audits if a['summary']['mode']==mode and a['summary']['mission']=='reverse_near')
    name=a['summary']['directory'];snapshots+=f'<figure><img src="results/{name}/scene.png" alt="{NAMES[mode]} Isaac Sim 실제 캡처"><figcaption>{NAMES[mode]}, seed {a["summary"]["seed"]}. '+link('results/'+name+'/navigation.gif','실제 주행 GIF')+'</figcaption></figure>'
body=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Go2 동기화 MPPI와 직접 후보 선택</title>
<style>body{{font:16px/1.7 'Malgun Gothic',sans-serif;max-width:1250px;margin:45px auto;padding:0 24px;color:#20303d;background:#fafbf9}}h1{{line-height:1.3}}h2{{margin-top:2.4em}}a{{color:#126b72}}table{{border-collapse:collapse;width:100%;font-size:13px}}td,th{{padding:9px;border-bottom:1px solid #d7dfdf;text-align:left;vertical-align:top}}th{{background:#eaf0ed}}.scroll{{overflow:auto}}.lead{{border-left:5px solid #167c79;padding:14px 20px;background:#edf4f1}}img{{max-width:100%;height:auto}}figure{{margin:25px 0}}figcaption,small{{color:#586773}}code{{font-size:.9em}}.grid{{display:grid;grid-template-columns:repeat(3,1fr);gap:14px}}@media(max-width:800px){{.grid{{grid-template-columns:1fr}}}}</style>
<p>Go2 EDU 시뮬레이션 연구 · 2026-12-11 · v8</p><h1>같은 관측의 반복 최적화를 막고,<br>평균 대신 유효 최저비용 후보를 적용하면?</h1>
<div class="lead"><strong>{statement}</strong><p>본비교 18회와 옆쪽 회귀 검사 3회. 각 실행은 실제 Isaac Sim PhysX·제공 Go2 보행 정책으로 새로 수행했으며, 실물 로봇 실험은 아닙니다.</p></div>
<h2>결과 판정</h2><p>도착은 Nav2의 위치 목표 판정과 1초 유지, 최종 오차 ≤0.35m, 물리 형상·전도 검사, 최종 0명령 구간 최대 이동 ≤5cm를 모두 확인합니다. 괄호는 기존의 종료 1초 드리프트 기준 도착 수입니다. 가까운 목표도 목표 중심까지 정확히 도달한 의미는 아닙니다. 실패 실행의 종료 시간과 성공 소요 시간을 같은 랩타임처럼 비교하지 않습니다.</p>
{table(['목표','방법','엄격 도착 (기존 기준)','최종 오차 m: 중앙값 [최소–최대]','유효 후보 0 비율','유효 후보 중앙값','전체 변화율 위반','형상 겹침/범위 초과 표본'],rows)}
<p>총 형상 겹침 {collision}표본, 측정 전신 범위 초과 {envelope}표본. 정상 선택 명령의 변화율 위반은 0이며, 무적격·충돌 거부·종료의 즉시 0명령 전환에서는 총 {rates}회 위반했습니다. 이 전환을 전체 위반 수에서 제외하지 않았습니다. 따라서 모든 출력이 변화율 제약을 지켰다고 주장할 수 없습니다.</p>
<h2>동기화에서 바꾼 규칙</h2><p>외부 관측마다 증가하는 ID를 부여하고, 제어기는 새 ID가 올 때까지 파라미터·costmap 잠금 밖에서 기다립니다. 그 관측에 묶인 자세·속도로 2000개 후보를 한 번만 평가하고, 실제 출력의 history·warm-start를 한 번 갱신합니다. 드라이버는 같은 ID의 ACK만 다음 물리 구간에 적용합니다. 벽시계에 맞춰 다시 호출되어도 같은 관측으로 재최적화하지 않습니다. 숨은 재시도·후보 재추출도 세 방식 모두 없습니다.</p>
<p>개발 seed 8030에서 같은 토큰 3회 추가 전송＋물리 시간 0.35초 일시정지 검사에서 추가 ACK/최적화는 0회였습니다. 본실험 전체 {len(frames):,}개 최적화 기록도 각각 서로 다른 관측 ID와 대응합니다. 목표를 이미 달성한 새 관측은 최적화 없이 0 ACK를 반환하므로 관측 수와 최적화 수가 다를 수 있습니다.</p>
<p>초기 활성화 전에 clock·TF가 진행되도록 했으며, 모든 arm의 costmap 발행 설정은 20Hz, 지도 갱신·외부 관측은 10Hz입니다. 이는 Nav2의 <code>last_publish + period &lt; now</code> 경계에서 발행을 기다리며 시계가 멈추는 문제를 피합니다. 헤더 시각이 현재라는 검사는 최신 scan 처리 완료까지 증명하지 않으며, 이번 장애물은 정적입니다.</p>
<h2>선택법만 분리한 비교</h2>
{table(['방법','후보 집합','출력 처리'],[[NAMES['original'],'원형 MPPI의 2000개 전체','원형 softmax 평균 → 원형 입력 제약 → Savitzky–Golay → 공통 보호'],[NAMES['mean'],'전체 2000개 중 동일한 hard-valid 부분집합','유효 집합 softmax 재정규화 평균, SG 없음 → 공통 보호'],[NAMES['best'],'가중평균 arm과 같은 hard-valid 부분집합','총비용 최저 후보의 원래 입력열 직접 적용, SG 없음 → 공통 보호']])}
<p>총비용에는 동일 critic와 gamma 입력항이 포함됩니다. 유효 후보는 원래 Gaussian 샘플을 변형하지 않고 검사합니다. 30열 전체 성분·평면 속도 한계와, 실제 직전 입력 대비 첫 실행 열 및 이후 열들의 변화율 한계, 실행 suffix의 costmap 충돌 예측을 통과해야 합니다. 원형 MPPI는 내부 예측 속도를 제한해도 원래 명령 후보 전체를 모두 제한하지 않으므로 적격 후보가 희소할 수 있습니다.</p>
<p>공통 보호는 실제 적용되는 offset1부터 29개 입력(2.9초)에 대해 변화율·속도·costmap footprint를 확인합니다. 원형 비용 계산의 rollout은 유지했습니다. 최저비용 arm은 유효한 경우 후보를 그대로 반환하고, 평균/최저비용 arm에서 공통 입력 투영이 2µ 이상 바꾸면 구현 오류로 중단하게 했습니다. 유효 후보가 없거나 최종 충돌 검사를 통과하지 못하면 즉시 0명령을 반환하고 상태를 기록합니다.</p>
<p>기존 MPPI arm도 같은 최종 보호와 1회 계산 예산을 사용하므로, 이전 비동기 바이너리를 그대로 재실행한 대조군은 아닙니다. 원형과 best의 차이에는 마스크·SG 제거 등이 함께 포함됩니다. 평균 연산만의 영향은 mean↔best와 같은 프레임의 shadow 출력으로 판단해야 합니다.</p>
<h2>비교가 실제로 성립한 프레임</h2><p>전체 {len(frames):,}프레임 중 무적격 {zero:,}개는 평균/최저비용 모두 후보를 고를 수 없는 경우입니다. 유효 후보가 있는 {len(eligible):,}프레임 중, 같은 후보·같은 비용에서 두 방식의 최종 입력 차이가 0.0001을 넘은 경우는 {different:,}개입니다. 이는 입력의 차이이며 별도 물리 재생으로 도착 효과를 입증한 수치는 아닙니다. 폐루프 실행은 방법별 관측과 nominal이 달라지므로 시각만 같은 후보가 동일하다고 가정하지 않았습니다.</p>
{table(['목표','실제로 실행한 방법','유효 후보 있는 프레임','그중 mean/best 입력 차이','전체 프레임','공통 계측 계산 중앙/P95 ms'],exposure)}
<h2>후보 부족의 위치</h2><p>아래 값은 프레임별 통과 후보 수의 중앙값입니다. 단독 검사는 서로 중첩되며 합산하지 않습니다. 마지막 열이 실제 충돌 검사 직전 입력 적격 집합입니다. 가속도 제약은 속도 명령의 변화율이며 실제 관절·발의 가속도 보장은 아닙니다.</p>
{table(['방법','성분 상한 전체','평면 상한 전체','첫 실행 변화율','미래 변화율 전체','성분＋평면','앞 조건＋첫 변화율','모든 입력 제약'],mask_rows)}
<h2>실제 주행 기록</h2>{images}<div class="grid">{snapshots}</div>
<h2>개별 실행: 실패·정지 검사를 함께 공개</h2>{table(['목표','방법','seed','판정','종료 시간 s','최종 오차 m','0명령 최대 이동 cm','변화율 위반','원시 근거'],details)}
<h2>고정한 조건과 해석 범위</h2><p>기존 방·의자 배치, 물리 충돌체 27개, 전신 형상 x[-0.53,0.38], y[-0.37,0.39]m와 각측 3cm 계획 패딩을 유지했습니다. 제공 Go2 RL 보행 정책, 물리 200Hz, 외부 관측·입력 10Hz, 참값 위치·무잡음 다중 높이 raycast를 사용했습니다. 전진 0.30·후진 0.15·횡 0.20m/s, 평면 크기 0.30m/s, 회전 0.70rad/s, 입력 변화율 0.60·0.40·1.50 단위/s, MPPI 2000후보·30열·dt0.1·temperature0.1·gamma0.015입니다. 추가 후진/저속 critic과 최소 속도 보정은 사용하지 않았습니다.</p>
<p>개발 seed 8030을 제외하고 8141/8142/8143에서 뒤쪽 두 목표를 실행했습니다. 옆쪽 회귀 검사는 seed8141 한 개이므로 재현성 주장을 확대하지 않습니다. 새 seed는 Gaussian 후보의 변화이며 물리 파라미터 랜덤화가 아닙니다. 초기 noise hash의 같은 seed 일치: {noise_consistent}. 잡음 재사용 설정(regenerate_noises=false)은 원형과 동일하며 reset/generation/hash를 기록했습니다.</p>
<p>계산 시간은 공통 비용 평가·모든 shadow 계산·trace 배열 복사를 포함하고 gzip 쓰기·센서·물리 시간 정지를 제외합니다. 따라서 세 선택기의 단독 속도 또는 실시간 10Hz 달성 근거가 아닙니다. 물리를 멈추고 ACK를 기다리는 기능 검증입니다. 충돌 예측은 0.1초 이산 근사이며 실제 물리 감시는 200Hz로 따로 검증했습니다. Go2 SPORT의 응답이나 실물 충돌 안전으로 일반화할 수 없습니다.</p>
<h2>재현·검토 자료</h2><p>'''+ ' · '.join([link('protocol.json','본실험 사전 고정 조건/해시'),link('results/summary.json','전체 수치'),link('verify_v8.py','독립 재계산기'),link('selection_runtime.hpp','공통 선택·충돌 검사'),link('sync_gate.hpp','관측 gate'),link('work/parent_preservation.json','v7 원본 해시 보존'),link('work/mutation_checks/summary.json','의도적 오류 4종 거부'),link('../navigation_mppi_diagnosis_v7/report.html','이전 비동기 진단')])+'''</p><p>재현: 최종 이미지와 고정 소스를 준비한 뒤 <code>python batch.py</code>. 이미 검증된 실행은 건너뛰며 미완료 실행을 자동 재시도하지 않습니다. 각 실행의 후보 2000개·비용·마스크·전체 세 shadow·history·ACK·물리 궤적은 results 안에 보존했습니다. 개발·실패한 초기화 프로브는 본비교에서 제외한 채 work/pilot 기록으로 남겼습니다.</p></html>'''
(HERE/'report.html').write_text(body,encoding='utf-8')
summary=dict(statement=statement,groups=grouped,trials=summaries,total_optimizer_frames=len(frames),zero_candidate_frames=zero,
    eligible_frames=len(eligible),mean_best_different_shadow_frames=int(different),noise_first_bank_same_seed_matches=noise_consistent,
    total_rate_violations=rates,collision_samples=collision,envelope_samples=envelope)
(HERE/'results'/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
(HERE/'findings_ko.txt').write_text(statement+'\n\n'+json.dumps(grouped,ensure_ascii=False,indent=2),encoding='utf-8')
print(statement);print('REPORT_BUILT',len(summaries),len(frames))
