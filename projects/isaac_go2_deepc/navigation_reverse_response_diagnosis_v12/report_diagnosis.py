from pathlib import Path
import sys,json,html,csv
R=Path(__file__).resolve().parent;sys.path.insert(0,r'D:\IsaacSim\dependencies\analysis_v7')
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':11})
d=json.loads((R/'results/diagnosis.json').read_text());trials=d['trials'];parent=d['parent_near_trials'];F=R/'figures'
def num(v,n=4):return f'{v:.{n}f}'
def table(headers,rows):return '<div class="scroll"><table><tr>'+''.join('<th>'+html.escape(h)+'</th>' for h in headers)+'</tr>'+''.join('<tr>'+''.join('<td>'+str(v)+'</td>' for v in row)+'</tr>' for row in rows)+'</table></div>'
def rr(folder):return [{k:float(v) for k,v in r.items()} for r in csv.DictReader((folder/'trace.csv').open())]
constant=[r for r in trials if r['world']=='free' and r['kind']=='constant']
fig,axes=plt.subplots(1,2,figsize=(11.5,4),layout='constrained')
for rep,marker in [(1,'o'),(2,'x')]:
    c=sorted([r for r in constant if r['repetition']==rep],key=lambda r:r['target_vx'])
    axes[0].plot([r['target_vx'] for r in c],[r['steady_mean_body_vx'] for r in c],marker=marker,label=f'초기화 반복{rep}')
axes[0].plot([-.15,.15],[-.15,.15],ls='--',color='#aaa',label='명령=몸통속도');axes[0].set(xlabel='속도 명령 vx [m/s]',ylabel='후반6초 평균 몸통 vx [m/s]',title='직접 명령: 전진/후진 응답 비대칭');axes[0].legend(fontsize=8)
for name in ['constant_-0.13_r1','constant_-0.15_r1','constant_+0.13_r1']:
    r=rr(R/'results/free'/name);axes[1].plot([x['t'] for x in r],[x['vx'] for x in r],label=name.replace('constant_','').replace('_r1',''))
axes[1].set(xlabel='2초 사전 안정화 이후 [s]',ylabel='실제 몸통 vx [m/s]',title='3초부터12초 동안 명령 유지');axes[1].legend()
fig.savefig(F/'direct_response.png',dpi=150);plt.close(fig)
fig,axes=plt.subplots(1,3,figsize=(13,4),layout='constrained',sharey=True)
for ax,seed in zip(axes,[8731,8732,8733]):
    source=R.parent/f'navigation_proposal_prior_v11/results/eval{seed}_prior_reverse_near_baseline'
    # Parent CSV has strings in state fields; only read the numeric plot columns.
    data=list(csv.DictReader((source/'trace.csv').open()));ax.plot([float(x['t']) for x in data],[float(x['vx']) for x in data],label='원래 폐루프 몸통',lw=2)
    for world,style in [('free','--'),('room',':')]:
        r=rr(R/'results'/world/f'replay_{seed}');ax.plot([x['t'] for x in r],[x['vx'] for x in r],ls=style,label='직접 재생 '+world)
    ax.set(title=f'seed{seed}의 적용 명령 재생',xlabel='기록 시간 [s]',ylabel='몸통 vx [m/s]');ax.legend(fontsize=8)
fig.savefig(F/'replay_response.png',dpi=150);plt.close(fig)
components=[r for r in trials if r['world']=='components'];labels=list(dict.fromkeys(r['component'] for r in components))
fig,axes=plt.subplots(1,2,figsize=(12,4.5),layout='constrained')
for rep,marker in [(1,'o'),(2,'x')]:
    c=[next(r for r in components if r['component']==name and r['repetition']==rep) for name in labels]
    axes[0].plot(range(len(c)),[r['steady_mean_body_vx'] for r in c],marker=marker,label=f'반복{rep}')
    axes[1].plot(range(len(c)),[r['steady_mean_planar_speed'] for r in c],marker=marker,label=f'반복{rep}')
for ax in axes:ax.set_xticks(range(len(labels)),labels,rotation=30,ha='right');ax.legend(fontsize=8)
axes[0].set(ylabel='평균 몸통 vx [m/s]',title='같은 정체 명령의 성분별 직접 개입');axes[1].set(ylabel='평균 평면 몸통 속력 [m/s]',title='회전만 하는 경우와 평면 이동 구분')
fig.savefig(F/'component_response.png',dpi=150);plt.close(fig)
stall=[]
for p in parent:
    if p['mode']=='prior':
        for w in p['windows']:
            if w['actual_mean_planar_speed']<.01 and w['command_mean'][0]<-.08:stall.append(dict(seed=p['seed'],**w))
assert len(stall)>0
model_rows=[]
for seed in [8731,8732,8733]:
    group=[w for w in stall if w['seed']==seed]
    model_rows.append([seed,len(group),num(np.median([w['actual_mean_body'][0] for w in group]),5),num(np.median([w['pred_mean_body'][0] for w in group]),5),num(np.median([w['actual_displacement3_m'] for w in group])),num(np.median([w['pred_displacement3_m'] for w in group])),num(np.median([w['xy3_m'] for w in group]))])
(R/'results/stalled_model_windows.json').write_text(json.dumps(stall,indent=2),encoding='utf-8')
main_rows=[[r['world'],r['name'],num(r['steady_mean_command_vx']),num(r['steady_mean_body_vx']),num(r['steady_mean_planar_speed']),num(r['relative_foot_motion_rms_m'],6),num(r['model_xy3_m']['median']) if r['model_xy3_m']['median'] is not None else 'N/A'] for r in trials]
component_rows=[[r['component'],r['repetition'],', '.join(num(x,3) for x in r['target_command']),num(r['steady_mean_body_vx']),num(r['steady_mean_body_wz']),num(r['steady_mean_planar_speed']),num(r['relative_foot_motion_rms_m'],6)] for r in components]
replays=[[r['world'],r['seed'],num(r['steady_mean_command_vx']),num(r['steady_mean_body_vx'],5),num(r['replay_vs_original_xy_m']['median']),num(r['replay_vs_original_xy_m']['max']),num(r['min_proxy_clearance']) if r['world']=='room' else '장애물 없음'] for r in trials if r['kind']=='replay']
total=sum(r['physics_samples'] for r in trials)
text=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Go2 후진 정체: 정책 응답과 예측 모델 구분</title>
<style>body{{font:16px/1.8 'Malgun Gothic',sans-serif;max-width:1200px;margin:35px auto;padding:0 24px;color:#263840;background:#fafbf9}}h1{{font-size:30px;line-height:1.4}}h2{{margin-top:2em}}img{{width:100%;height:auto}}table{{border-collapse:collapse;width:100%;font-size:13px}}th,td{{padding:9px;border-bottom:1px solid #d8dfdd;text-align:left}}th{{background:#eaf0ec}}.scroll{{overflow-x:auto}}.lead{{background:#edf4ef;border-left:5px solid #168176;padding:15px 20px}}a{{color:#087682}}small{{color:#536768}}</style>
<h1>후진 명령에도 몸통이 정체하는 원인 분리</h1><p>2026-12-12 · Isaac Sim 6.2.0 · 주 진단26회＋성분 분리16회 · 총{total:,}개200Hz 물리표본</p>
<div class="lead"><strong>명령→실제 이동의 비선형 응답과, 이를 정확히 예측하지 못한 모델 문제를 함께 확인했습니다.</strong><p>MPPI와 예측 모델을 제어 루프에서 제외해도 정체가 재현됩니다. 한편 실제로 정체한 입력을 NARX는 지속적인 이동으로 예측합니다. 따라서 몸통이 안 움직인 현상 자체와, 제어기가 그 입력을 계속 선택한 문제를 구분해야 합니다.</p></div>
<h2>1. 제어기 없이도 저속 후진에서 멈추는가</h2><p>같은 stock Go2 policy·로봇·바닥·200Hz 물리·10Hz 명령에서, 로봇과 정책을 매회 초기화했습니다. 2초 사전 안정화＋3초zero＋12초 명령 유지＋2초zero이며, vx 변화량≤.06m/s/0.1초를 유지했습니다. 순수 vx=0,±.06,±.10,±.13,±.15m/s를 두 번씩, 두 번째에는 순서를 뒤집어 실행했습니다. 표와 그래프의 정상 구간은 드라이브 후반6초(9&lt;t≤15s)입니다.</p>
<img src="figures/direct_response.png"><p>이 조건에서 −.13m/s까지의 시험점은 몸통이 거의 정지하지만 −.15m/s는 실제 후진합니다. 같은 크기의 전진은 이동합니다. 이는 시험한 점들 사이의 강한 비선형성·방향 비대칭이며, 정확한 고정 임계값을 식별하거나 모든 초기 상태의 deadband를 증명한 결과는 아닙니다. 초기 잠깐의 이동과 장시간 지속 이동도 구분합니다.</p>
<h2>2. 실패 당시 입력을 그대로 주면 어떻게 되는가</h2><p>새 seed8731/8732/8733 수정형의 <em>실제 적용 입력</em>을 보존해 최적화 없이 재생했습니다. 자유 바닥과 같은 고체 방·의자 배치에서 각각 한 번씩 시험했습니다. 원본과 같은 초기화 및 입력/물리 순서를 사용했지만 렌더링·센서·ROS 계산은 제외했으므로 원본 궤적의 bit 단위 동일 재현을 전제하지 않습니다.</p><img src="figures/replay_response.png">
{table(['세계','원본seed','평균입력vx','몸통vx','원본과 xy차 median','원본과 xy차 max','최소 proxy여유 m'],replays)}
<p>평균 입력/몸통 속도는 재생8&lt;t≤12초 구간입니다. 종료zero 이후의 반동은 포함하지 않습니다. 여기의 정체 명령은 순수 후진이 아니라 후진·횡이동·회전의 혼합입니다. 따라서 순수 vx 시험만으로 실제 실패 전체를 설명하지 않고 아래 성분 개입도 별도로 수행했습니다. 재생은 고정 입력 시험이며 대안 MPPI의 목표 도달 결과가 아닙니다.</p>
<h2>3. 횡이동·회전 성분의 영향</h2><p>기존 seed8731의 정체 구간8&lt;t≤12초 평균 명령을 기준으로 vx,vy,wz 단독·쌍·전체 조합과, 전체 조합의 vx만−.15로 바꾼 경우를 각각 두 번 시험했습니다. 이는 기존 기록을 본 뒤 설계한 별도의 2차 진단입니다. 실행 전 <a href="ablation_protocol.json">별도 계획과 입력</a>을 동결했고 보행 정책·제어 비용·NARX는 재학습하지 않았습니다. 명령 변화율은 축별(.06,.04,.15)/.1초로 제한했습니다.</p><img src="figures/component_response.png">
{table(['성분','반복','명령 vx,vy,wz','몸통vx','몸통wz','평면속력','몸통 기준 발 움직임 RMS m'],component_rows)}
<p>동일 초기화에서 실제 정체 명령의 회전 성분을 제거한 vx+vy 조합은 이동하지만, 전체 조합은 정체합니다. 전체 조합의 후진 명령만−.15m/s로 키운 경우에도 정체하므로 단일 vx 임계값만으로 실제 실패를 설명할 수 없습니다. 회전 명령을 포함한 현재 정책의 합성 응답이 중요한 요인입니다. 이는 다른 정책·초기 자세·마찰 조건의 보편적 단조 응답을 주장하는 결과가 아닙니다.</p>
<p>평면 속력은 yaw 회전을 포함하지 않습니다. 발 움직임은 실제 PhysX 발 링크 위치를 몸통 좌표로 옮긴 후 시간 평균에서의 편차 RMS이며, 발 접촉·지면 반력·관절 토크나 의도적 보행 여부를 직접 측정한 값은 아닙니다. 전체 혼합 명령의 후반 구간에서는 발 링크도 거의 정지했습니다. 몸통 위치 추정만 발 동작을 놓쳐 이동이 사라져 보이는 현상으로 설명되지 않습니다.</p>
<h2>4. 고정 예측 모델은 무엇을 잘못 예측했나</h2><p>원래 세 근거리 실패 기록의6초 이후, 연속3초 fresh구간 중 실제 평균 평면 속력&lt;.01m/s이고 평균 후진 명령&lt;−.08m/s인 창을 사후 선택했습니다. 매 창마다 실제6단계 몸통/입력 이력으로 시작해 실제로 적용됐던 미래 입력30개를 고정 NARX에 넣었습니다. 최적화 후보나 가상의 입력을 정답으로 사용하지 않습니다. 창은1초 간격으로 겹치므로 독립 표본 수나 유의성으로 해석하지 않습니다.</p>
{table(['원본seed','창 수','실제 평균vx median','예측 평균vx median','실제3초변위 median m','예측3초변위 median m','3초endpoint오차 median m'],model_rows)}
<p>이것은 실제 정체 상태에서도 예측 모델이 이동을 예상하는 오류입니다. 이번에도 세 seed의 저장 C++ 프레임9개에서 후보의 속도·궤적·투영 후 계획을 오프라인 NARX와 대조해 최대오차&lt;5e−5를 확인했습니다. 미래 입력을 한 단계 잘못 정렬한 대안은9개 모두 이 검사를 통과하지 못했습니다. <a href="evidence/prediction_deployment_parity.json">배포식·시간 정렬 대조</a>. 입력-출력 물리 시간 정렬은200Hz 실제 좌표와도 별도 대조했습니다. 따라서 이번 결과는 단순한 오프라인 계산/배포식 불일치로 설명되지 않습니다.</p><p>순수 후진 −.13의 오차와 혼합 입력의 오차 크기는 다를 수 있습니다. 연속체 모델의 평활화, 학습 데이터의 부족, 관절/발/정책 내부 상태를 생략한0.6초 몸통 이력 중 어느 것이 주원인인지는 이번 시험만으로 분리하지 않습니다.</p>
<h2>판단 범위</h2><ul><li>정체 발생 자체: 최적화·NARX 없이도 재현되는 현재 보행 정책＋물리계의 명령 응답 특성입니다.</li><li>정체를 예측하지 못한 부분: 고정 NARX의 실제 입력 기반3초 예측 오류가 별도로 확인됩니다. 모든 실패를 γ항이나 예측 모델 구현 버그 하나로 돌릴 수 없습니다.</li><li>명령 소실/몸통 측정 누락: 직접 입력 배열과 매20개 물리 입력을 정확 대조했고, 실제 PhysX root pose·링크 pose 및 차분 속도가 일치합니다.</li><li>정책 내부 원인: SDK의 명령 전달 경로는3축을 그대로 관측으로 전달하지만, 신경망·PD·접촉의 합성 응답 중 어느 내부 기전이 정체를 만드는지는 확인하지 않았습니다. 하드코딩된 임계값이 있다고 주장하지 않습니다.</li></ul>
<p><strong>여기서 보행 정책은 NVIDIA가 Isaac Sim에 제공한 Go2 flat-terrain 정책입니다. 실제 Go2 EDU의 Unitree SPORT 정책과 동일하지 않으므로 실물의 후진 임계값이나 고장으로 일반화하지 않습니다.</strong> 정상 목표 도달·실시간 내비게이션 개선 시험이 아니라 고정 입력 원인 진단입니다.</p>
<h2>전체 기록과 검증</h2>{table(['세계','실행','명령vx','몸통vx','평면속력','발RMS m','NARX3초오차 median m'],main_rows)}
<p>모든 실행에서 입력 배열↔각200Hz 적용 입력, 실제root↔link 위치, 0.1초 몸통 속도 재계산을 검증했습니다. 초기화는 같은 물리 환경을 재사용하므로 두 반복은 독립 물리 파라미터나 잡음 seed가 아닙니다. free의 clearance999는 장애물이 없다는 표시값이며 측정 거리로 읽지 않습니다. 고정 입력 시험이므로 응급/종료zero를 포함한 재생의 변화율 예외는 원본 그대로입니다. 실물 로봇에는 접속하지 않았습니다.</p>
<p><a href="protocol.json">주26회 계획</a> · <a href="ablation_protocol.json">성분16회 계획</a> · <a href="results/steady_response.csv">전체CSV</a> · <a href="results/diagnosis.json">물리/예측 진단JSON</a> · <a href="results/stalled_model_windows.json">정체 구간 예측창</a> · <a href="../navigation_proposal_prior_v11/report.html">원본v11</a> · <a href="probe.py">직접명령 진단 코드</a></p></html>'''
(R/'report.html').write_text(text,encoding='utf-8')
print('REPORT_CREATED',len(trials),total,'stall_windows',len(stall));print(json.dumps(model_rows))
