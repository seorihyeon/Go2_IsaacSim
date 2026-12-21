"""Mechanism diagnosis from all candidate traces and matched native replays."""
from pathlib import Path
import csv,html,json,os,collections
from trace_io import np,read,seq,candidates
from analyze_optimizer import feasible
HERE=Path(__file__).resolve().parent
os.environ['MPLCONFIGDIR']=str(HERE/'work/mplconfig')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
MODES={'existing':'기존 MPPI','reverse':'후진 선호＋저속 비용','preference':'후진 선호만'}
COLORS={'actual':'#b4613b','mean':'#326da0','candidate':'#388b65','unfiltered_mean':'#a68a3d'}
ARMS={'actual':'실제 후속 명령','mean':'SG 후 평균','candidate':'선택 원후보','unfiltered_mean':'제약 후·SG 전 평균'}
def load(p):return json.loads(p.read_text(encoding='utf-8'))
def case_title(mission,mode):return MODES[mode]+' · 뒤'+('.45m' if mission=='reverse_near' else '.9m')
def main():
    protocol=load(HERE/'protocol.json');records=[];selected=[]
    for t in protocol['trials']:
        name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";record=load(HERE/'results'/name/'optimizer_analysis.json')
        selection=load(HERE/'results'/name/'command_row_selection.json');record['selected_branch']=selection['selected_branch']
        value=load(HERE/'results'/name/'verification.json');frames=record['frames_data'];by_id={f['cycle_id']:f for f in frames}
        stall=[by_id[r['cycle_id']] for r in selection['observed_rows'] if r['stalled']]
        keys=[tuple([f['stamp_s']]+[f['metadata'][k] for k in ['x','y','yaw','speed_vx','speed_vy','speed_wz']]) for f in frames]
        repeated=collections.Counter(keys)
        record['summary']=dict(directory=name,mode=t['mode'],mission=t['mission'],repetition=int(t['label'][-1]),
            verdict=value['verdict'],final_error_m=value['position_error_m'],frames=len(frames),unique_observations=len(repeated),
            maximum_cycles_per_observation=max(repeated.values()),matched_applied_rows=record['matched_applied_rows'],stall_rows=len(stall),
            weak_weighted=sum(f['weighted'][0]>-.12+1e-6 for f in stall),weak_filtered=sum(f['filtered'][0]>-.12+1e-6 for f in stall),
            weak_best_first=sum(f['best_command'][0]>-.12+1e-6 for f in stall),
            weighted_vx_range=[min(f['weighted'][0] for f in stall),max(f['weighted'][0] for f in stall)] if stall else None,
            filtered_vx_range=[min(f['filtered'][0] for f in stall),max(f['filtered'][0] for f in stall)] if stall else None,
            ess_range=[min(f['ess'] for f in stall),max(f['ess'] for f in stall)] if stall else None)
        records.append(record)
        if t['label']=='diag1':selected.append(record)
    jobs=load(HERE/'results/branch_jobs.json');branches=[load(HERE/'results'/('replay_'+j['name'])/'verification.json') for j in jobs['jobs']]
    actual={b['source']:b for b in branches if b['arm']=='actual'}
    for b in branches:
        reference=actual.get(b['source'])
        b['source_future_replay_matched']=bool(reference and reference['aligned'] and reference['actual_future_position_max_error_m']<=1e-4)
        b['causal_qualified_initial_motion']=bool(b['qualified_initial_motion'] and b['source_future_replay_matched'])
    study=dict(diagnostics=[r['summary'] for r in records],branches=branches,skipped_branch_cases=jobs['skipped'],
               counts=dict(trials=len(records),optimizer_cycles=sum(r['frames'] for r in records),branches=len(branches),
                           qualified_candidate=sum(b['causal_qualified_initial_motion'] for b in branches if b['arm']=='candidate')))
    (HERE/'results/study_summary.json').write_text(json.dumps(study,indent=2)+'\n',encoding='utf-8')
    plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':9})
    fig,axes=plt.subplots(2,3,figsize=(16,9),layout='constrained')
    for record,ax in zip(selected,axes.flat):
        chosen=record['selected_branch'];title=case_title(record['mission'],record['mode'])
        if chosen is None:ax.text(.5,.5,'사전 조건에 맞는 정체 없음',ha='center',transform=ax.transAxes);ax.set_title(title);continue
        frame=read(HERE/chosen['file']);a=frame['arrays'];c=candidates(a);offset=int(chosen['metadata']['shift']);w=a['weights'].ravel();cost=a['total_cost'].ravel()
        ax.scatter(c[:,offset,0],cost-cost.min(),s=8,c='#bfc7cc',alpha=.4,label='전체 후보')
        valid=feasible(c[:,offset:offset+10],chosen['metadata']);use=valid&(w>1e-5)
        ax.scatter(c[use,offset,0],(cost-cost.min())[use],s=20,c=np.log10(w[use]),vmin=-5,vmax=0,cmap='viridis',label='입력 제약 내1초 후보·가중치색')
        pick=chosen['selected_candidate'];ax.scatter(c[pick,offset,0],cost[pick]-cost.min(),c='#bb315c',s=100,marker='*',label='실제 재생할 후보')
        ax.axvline(chosen['weighted'][0],c=COLORS['mean'],label='평균 직후')
        ax.axvline(chosen['filtered'][0],c=COLORS['actual'],ls='--',label='SG 후')
        ax.set_yscale('symlog',linthresh=.1);ax.set_ylim(bottom=0)
        ax.yaxis.set_major_formatter(lambda value,position:f'{value:g}')
        ax.set(title=title,xlabel='실행 index1의 vx [m/s]',ylabel='최소 대비 총비용');ax.grid(alpha=.2);ax.legend(fontsize=6)
    fig.savefig(HERE/'figures/candidate_costs.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(2,3,figsize=(16,8),layout='constrained')
    for record,ax in zip(selected,axes.flat):
        chosen=record['selected_branch'];ax.set_title(case_title(record['mission'],record['mode']))
        if chosen is None:continue
        a=read(HERE/chosen['file'])['arrays'];c=candidates(a);offset=int(chosen['metadata']['shift']);w=a['weights'].ravel()
        ax.hist(c[:,offset,0],bins=35,weights=w,color='#88aabc',label='후보 가중치 질량')
        ax.axvline(-.12,c='#888',ls=':',label='순수축 측정 참고값')
        ax.axvline(chosen['weighted'][0],c=COLORS['mean'],label='가중평균')
        ax.axvline(chosen['filtered'][0],c=COLORS['actual'],ls='--',label='SG 후')
        ax.set(xlabel='실행 index1의 vx [m/s]',ylabel='가중치 합');ax.legend(fontsize=6);ax.grid(alpha=.2)
    fig.savefig(HERE/'figures/weight_distribution.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(2,3,figsize=(16,8),layout='constrained')
    for record,ax in zip(selected,axes.flat):
        chosen=record['selected_branch'];ax.set_title(case_title(record['mission'],record['mode']))
        if chosen is None:continue
        a=read(HERE/chosen['file'])['arrays'];best=chosen['best_candidate'];pick=chosen['selected_candidate']
        costs=chosen['cost_breakdown'];names=list(costs)
        delta=[costs[k]['selected']-costs[k]['best'] for k in names]
        gamma=(a['total_cost']-a['critic_total']).ravel();delta.append(float(gamma[pick]-gamma[best]));names.append('gamma')
        labels=[n.replace('Critic','').replace('Go2GoalMotion','Go2extra') for n in names]
        ax.bar(labels,delta,color=['#b66d4e' if d>0 else '#32866f' for d in delta]);ax.tick_params(axis='x',rotation=55)
        ax.set_ylabel('선택 후보 - 최소총비용 후보');ax.axhline(0,c='#444',lw=.5);ax.grid(axis='y',alpha=.2)
    fig.savefig(HERE/'figures/cost_components.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(2,3,figsize=(16,8),layout='constrained')
    for record,ax in zip(selected,axes.flat):
        with (HERE/'results'/record['directory']/'trace.csv').open() as f:rows=list(csv.DictReader(f))
        result=load(HERE/'results'/record['directory']/'result.json');times=[float(r['t'])-result['goal_time'] for r in rows]
        ax.plot(times,[float(r['applied_vx']) for r in rows],label='실제 적용 명령',color=COLORS['actual'])
        ax.plot(times,[float(r['vx']) for r in rows],label='실제 몸 vx',color='#444',alpha=.7)
        ax.axhline(-.12,c='#888',ls=':',label='순수축 측정 참고값 -.12')
        if record['selected_branch']:ax.axvline(record['selected_branch']['applied_row']['t']-result['goal_time'],c='#bb315c',ls='--',label='선정 정체')
        ax.set(xlim=(0,None),title=case_title(record['mission'],record['mode']),xlabel='목표 발행 후[s]',ylabel='속도[m/s]');ax.grid(alpha=.2);ax.legend(fontsize=6)
    fig.savefig(HERE/'figures/stall_timeline.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(2,3,figsize=(16,8),layout='constrained')
    for record,ax in zip(selected,axes.flat):
        values=[b for b in branches if b['source']==record['directory']];ax.set_title(case_title(record['mission'],record['mode']))
        if not values:ax.text(.5,.5,'분기 미선정',ha='center',transform=ax.transAxes);continue
        x=np.arange(len(values));ax.bar(x-.15,[b['drive']['backward_m']*100 for b in values],.3,label='1초 후방 이동',color=[COLORS[b['arm']] for b in values])
        ax.bar(x+.15,[b['after_stop']['backward_m']*100 for b in values],.3,label='2초 정지 뒤 순후방 이동',color=[COLORS[b['arm']] for b in values],alpha=.4)
        ax.set_xticks(x,[ARMS[b['arm']] for b in values],fontsize=8);ax.axhline(2.5,c='#888',ls=':',label='초기 이동 판정2.5cm')
        ax.set_ylabel('초기 몸 좌표 후방 이동[cm]');ax.grid(axis='y',alpha=.2);ax.legend(fontsize=6)
    fig.savefig(HERE/'figures/native_branches.png',dpi=170);plt.close(fig)
    metric_table=''.join('<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in [r['summary']['directory'],r['summary']['verdict'],r['summary']['frames'],r['summary']['unique_observations'],r['summary']['maximum_cycles_per_observation'],r['summary']['stall_rows'],r['summary']['weak_weighted'],r['summary']['weak_filtered']])+'</tr>' for r in records)
    branch_table=''.join('<tr><td>'+html.escape(b['source'])+f'</td><td><a href="results/{b["directory"]}/verification.json">{ARMS[b["arm"]]}</a></td>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in [f"{b['drive']['backward_m']*100:.2f}",f"{b['after_stop']['goal_progress_m']*100:.2f}",f"{b['max_stopping_excursion_m']*100:.2f}",b['causal_qualified_initial_motion'],f"{b['prefix_position_max_error_m']:.2g}",b['overlaps'],b['geometry']['envelope_violation_physics_samples']])+'</tr>' for b in branches)
    chosen_table=''
    for r in selected:
        c=r['selected_branch']
        if c is None:continue
        chosen_table+='<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in [r['directory'],f"{c['applied_row']['t']:.1f}",c['cycle_id'],c['selected_candidate'],f"{c['selected_weight']:.3g}",f"{c['strong_first_mass']:.3g}",f"{c['rear_prefix_mass']:.3g}",f"{c['ess']:.2f}",f"{c['best_command'][0]:.4f}",f"{c['weighted'][0]:.4f}",f"{c['constrained'][0]:.4f}",f"{c['filtered'][0]:.4f}"])+'</tr>'
    links=''.join(f'<li>{html.escape(r["directory"])}: <a href="results/{r["directory"]}/optimizer_analysis.json">후보 분석</a> · <a href="results/{r["directory"]}/command_row_selection.json">정본 행 선정</a> · <a href="results/{r["directory"]}/verification.json">물리 검증</a> · <a href="results/{r["directory"]}/navigation.gif">영상</a></li>' for r in records)
    findings=(HERE/'findings_ko.txt').read_text(encoding='utf-8')
    body=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><title>Go2 MPPI 가중평균 정체 진단</title><style>body{{max-width:1450px;margin:30px auto;padding:0 20px;font:16px/1.7 "Malgun Gothic",sans-serif;color:#253b46;background:#f7fafb}}table{{border-collapse:collapse;font-size:12px;width:100%;background:white}}td,th{{border:1px solid #d4dfe5;padding:7px}}img{{max-width:100%}}.lead{{padding:20px;background:#dfedf1;border-left:5px solid #267b96;white-space:pre-line}}a{{color:#066c93}}</style>
<h1>Go2 MPPI · 후보와 가중평균의 실제 정체 원인</h1><p>2026-12-11 · Isaac Sim6.2 native 제공 Go2 보행 정책 · Nav2 Jazzy1.3.14 · 실물 미접속</p><div class="lead">{html.escape(findings)}</div>
<p>최종 진단12회(뒤0.45/0.9m × 기존/후진선호＋저속비용/후진선호만 ×2회), optimizer {study['counts']['optimizer_cycles']:,}회 전체2,000후보를 기록했습니다. 별도 계측 예비 주행1회는 본 집계에서 제외했습니다. 분기 {len(branches)}회는 원래18회와사후진단보완6회로 구분하며, 자율 주행 성공 횟수에 더하지 않습니다.</p>
<h2>사전 선정 정체에서 어느 단계가 입력을 약하게 했는가</h2><p>실제 실행 index는0이 아니라1입니다. 표의 총비용에는 critic합과gamma 제어비용이 모두 포함됩니다. 선택 후보는1초 입력 제약을 만족하는 강한 후진 prefix 중 최대 가중치 후보이며, 그 결과를 보고 후보를 바꾸지 않았습니다. 유효한 전체30단계 후보 수와10단계 prefix 수는 원시 분석에서 별도로 기록했습니다.</p>
<table><tr><th>주행</th><th>simtime[s]</th><th>cycle</th><th>후보ID</th><th>후보 가중치</th><th>강한첫입력 가중치합</th><th>강한 유효prefix 가중치합</th><th>ESS</th><th>최소비용후보 vx</th><th>평균 vx</th><th>제약후 vx</th><th>SG후 vx</th></tr>{chosen_table}</table>
<img src="figures/weight_distribution.png" alt="후진 후보 가중치 분포와 평균·필터 입력"><p>첫 입력이 강한 것과1초 내내 입력 제약을 만족하며 강한 후진을 유지하는 것은 별개입니다. 표의 두 가중치합을 구분합니다. 가중치가 작은 특정 후보가 실제로 움직여도, 그것만으로 평균 희석이 유일한 실패 원인이라는 뜻은 아닙니다.</p>
<img src="figures/candidate_costs.png" alt="실행 후보 입력과 비용·평균·SG출력"><p>회색은 전체 후보이며 절대 속도 한계까지 충족한 후보만을 뜻하지 않습니다. 색 있는 점은1초 입력 제약 내 후보 중 가중치가10⁻⁵보다 큰 후보입니다. 별은 사전 규칙으로 선택한 원후보이며, 비용이 불리해 가중치가 작아도 그대로 재생합니다.</p>
<img src="figures/cost_components.png" alt="선택한 원후보가 최소비용 후보보다 불리하게 평가된 비용 성분"><p>양수는 선택 후보를 더 불리하게 평가한 비용입니다. Goal비용이 좋아도 보조비용이나gamma항 때문에 가중치가 작아질 수 있습니다. Go2extra는 기존 후진/저속 보조 critic 전체이며, 그 내부의 방향·저속·회전 항을 따로 분해한 기록은 아닙니다.</p>
<h2>같은 실제 보행 상태에서 명령을 바꿨을 때</h2><p>각 분기는 새 native 프로세스로 시작해 기록된 전체 명령 prefix를 같은 순서로 재생했습니다. 마지막1초19개링크 위치오차≤0.1mm,quat성분오차≤0.001,마지막0.1초 링크속도오차≤0.005m/s를 모두 요구했습니다. 실제 후속 명령 분기는 다음1초 궤적도 원본과0.1mm 이내여야 합니다.</p>
<p>실제 후속 명령, 고정된 최종 평균 시퀀스, 선택한 원후보의 실행 index1부터10개 명령을 각각1초 적용한 뒤2초 정지했습니다. 후보 prefix에는 같은 입력 상한과 평면 속도 크기를 검사했으며, 후보를 투영해 유리하게 고치지 않았습니다. 전체 horizon 실현 가능성이나4초 지속속도·자율 도착을 검증한 실험은 아닙니다.</p>
<p>원래18회와별도로,평균과SG의물리효과를구분하려고모든같은6개상태에 <strong>제약후·SG전평균</strong>을추가했습니다. 상태나후보를결과에맞춰다시고르지않았습니다. 이는순수한제약전평균이아니므로1초전체효과는평균＋제약단계와SG단계를비교한결과입니다. <a href="branch_extension_protocol.json">추가진단프로토콜과단계별변화량</a>을분리보존했습니다.</p>
<img src="figures/native_branches.png" alt="평균과 후보의 실제 Go2 분기 이동"><table><tr><th>원본</th><th>분기</th><th>1초 후방이동[cm]</th><th>정지후 목표진전[cm]</th><th>정지최대[cm]</th><th>초기이동＋형상/정지 통과</th><th>접두 위치오차[m]</th><th>겹침</th><th>전신범위초과</th></tr>{branch_table}</table>
<p>마지막 통과 판정은 상태재현 일치·원본후속1초의actual분기재현·장애물겹침0·전도0·고정전신범위초과0·정지최대≤5cm·1초 순후방 이동&gt;2.5cm의 교집합입니다. 단순히 후보가 움직였다는 사실과 안전·정지 기준 통과를 구분합니다. 반사실 실행은 위반까지 포함해 측정한 feasibility 시험이며, 위반 후의 이동을 안전한 후보의 성과로 세지 않습니다.</p>
<h2>관측이 멈춘 동안의 반복 최적화</h2><p>이 어댑터는 계산 중 물리가 기다립니다. 동일 버전 <a href="evidence/controller_server.cpp">ControllerServer 코드</a>는 WallRate를 사용합니다. 그 조합에서 같은 관측을 여러 번 최적화하고 시퀀스·SG history를 갱신한 기록을 확인했습니다. 따라서 평균/필터 대수 검증과 실제 상태 분기 결과는 유효하지만, 전체 실패를 MPPI 알고리즘 자체의 한계로 일반화할 수 없습니다. 동기화 방식은 이번 계측에서 수정하지 않았습니다.</p>
<table><tr><th>실행</th><th>판정</th><th>optimizer cycles</th><th>서로 다른 관측</th><th>같은 관측 최대 반복</th><th>정체 관측</th><th>평균vx가참고값보다약함</th><th>SG후vx가참고값보다약함</th></tr>{metric_table}</table>
<img src="figures/stall_timeline.png" alt="명령과 실제 몸통 속도의 정체 시계열"><p>−0.12m/s는 이전 순수축 정지출발 측정의 참고 명령이며, 회전/횡이동/보행 상태가 다른 모든 시퀀스의 보편적인 이동 임계값이 아닙니다. 정체는1초간|몸vx|&lt;0.015m/s이고목표거리&gt;0.26m인 구간으로 정의했습니다.</p>
<h2>기록·검증·범위</h2><p>원래 계산식은 유지하고 비용/배열 복사를 추가했습니다. softmax,critic별합,gamma,가중합,입력한계,SG history,실행offset과warmstart를 기록 배열에서 독립 재계산했습니다. 잘못된 비용 부호·필터 생략·실행 index0을 일부러 넣은 검사도 거부됐습니다. 명령 callback의 monotonic시각·값·순서로 유일 매칭된 행만 원인 분기에 사용했습니다.</p>
<p>실제27충돌체,고정bounds x[−.53,.38],y[−.37,.39]m와각측3cm패딩,방배치,입력한계,200Hz물리/10Hz관측,후보2000개·30×.1초·temperature.1·gamma.015를 유지했습니다. Gaussian잡음은기존regenerate_noises=false를유지해초기화/리셋때생성한잡음을명목시퀀스주변에재사용합니다. 계측은 파일I/O와스케줄링을바꾸므로 이전v6의동일궤적·동일성공률을보장하는비교가아닙니다. 참값위치·무잡음raycast·실물미접속이며실시간성능을주장하지않습니다.</p>
<p>같은 명령이 여러 관측에 유지될 때 마지막 행이 덮어써지던 분석 편의필드는 원동결 자료로 보존했습니다. 최종 분기와 표는 모든 행을 유지해 처음 적격 행을 고른 <strong>정본 행 선정</strong> 파일을 사용합니다. 원후보 분석의 기존 selected_branch 필드를 최종 선정 시점으로 사용하지 마십시오.</p>
<ul>{links}</ul><p><a href="protocol.json">동결 프로토콜</a> · <a href="results/study_summary.json">집계</a> · <a href="results/release_audit.json">배포검증</a> · <a href="results/image_audit.txt">실제 이미지 확인</a> · <a href="README_ko.txt">재현 안내</a> · <a href="quality_review_ko.txt">독립검토</a> · <a href="delivery_manifest.json">파일해시</a> · <a href="../navigation_reverse_v6/report.html">이전 비교</a></p>
<p>원본 근거: <a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/src/optimizer.cpp">1.3.14 Optimizer</a> · <a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/include/nav2_mppi_controller/tools/utils.hpp">SG 필터</a> · <a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_controller/src/controller_server.cpp">ControllerServer</a>. 설치optimizer.hpp/utils.hpp와내려받은동일버전헤더는cmp일치를확인했습니다.</p></html>'''
    (HERE/'report.html').write_text(body,encoding='utf-8')
    print(json.dumps(study['counts']))
if __name__=='__main__':main()
