"""Report frozen comparisons without treating issued commands as goal success."""
from pathlib import Path
import os,sys,csv,json,math,html,statistics
HERE=Path(__file__).resolve().parent
sys.path.insert(0,r'D:\IsaacSim\dependencies\analysis_v7')
os.environ['MPLCONFIGDIR']=str(HERE/'work/mplconfig')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from layout import build_layout

MODES={'existing':'기존 MPPI·공통 상한','reverse':'후진 선호＋저속 응답 비용','preference':'후진 선호만','original':'v5 원래 상한 참고'}
COLORS={'existing':'#b3613d','reverse':'#167b9b','preference':'#895baa','original':'#777777'}
CASES=[('reverse_near','baseline'),('reverse_goal','baseline'),('lateral_goal','baseline'),('room','baseline'),('room','pulled_chairs'),('room','blocked_main')]
TITLES=['뒤쪽0.45m','뒤쪽0.9m','옆쪽1m','기본 방 배치','의자 인출','주통로 차단']
VERDICTS={'arrived':'도착·엄격정지 통과','stopping_violation':'도착했으나 최대 정지변위 초과','navigation_aborted':'내비게이션 중단','no_route_stopped':'경로 없음·정지','not_arrived':'도착·정지 미확인','envelope_violation':'측정 전신범위 초과','proxy_overlap':'장애물·고정형상 겹침','fallen':'전도','planner_timeout':'계획 시간 초과','goal_rejected':'목표 거절'}

def read_rows(path):
    with path.open(newline='',encoding='utf-8') as f:return list(csv.DictReader(f))

def main():
    protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
    metrics=[]
    for t in protocol['trials']:
        name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}"
        value=json.loads((HERE/'results'/name/'verification.json').read_text(encoding='utf-8'))
        value.update(role=t['role'],repetition=int(t['label'][-1]));metrics.append(value)
    assert len(metrics)==32
    responses=[]
    for label in ['response_sweep','response_extended','response_mixed','response_buffer']:
        responses.extend(json.loads((HERE/'results'/label/'summary.json').read_text(encoding='utf-8'))['results'])
    groups=[]
    for case,title in zip(CASES,TITLES):
        for mode in MODES:
            selected=[m for m in metrics if (m['mission'],m['scenario'],m['mode'])==(*case,mode)]
            if not selected:continue
            arrived=[m for m in selected if m['arrival_with_original_stopping_definition']]
            groups.append(dict(mission=case[0],scenario=case[1],title=title,mode=mode,total=len(selected),
                arrived=len(arrived),strict_arrived=sum(m['verdict']=='arrived' for m in selected),
                reverse_dominant=sum(m['reverse_dominant_arrival'] for m in selected),
                elapsed_range=[min(m['elapsed_from_goal_s'] for m in arrived),max(m['elapsed_from_goal_s'] for m in arrived)] if arrived else None,
                max_stop_m=max(m['maximum_final_zero_displacement_m'] for m in selected),
                overlap=sum(m['footprint_overlap_physics_samples'] for m in selected),
                envelope=sum(m['envelope_violation_physics_samples'] for m in selected),
                final_error_range=[min(m['position_error_m'] for m in selected),max(m['position_error_m'] for m in selected)]))
    (HERE/'results/aggregate.json').write_text(json.dumps(groups,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    summary=dict(protocol=protocol,metrics=metrics,response_conditions=len(responses),response_sessions=4,responses=responses,
                 scope='native supplied Go2 policy only; no real robot, no SLAM/sensor noise, physics pauses for computing')
    (HERE/'results/study_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':9})
    fig,axes=plt.subplots(2,3,figsize=(16,9),layout='constrained')
    for ax,case,title in zip(axes.flat,CASES,TITLES):
        if case[0]=='room':
            for b in build_layout(case[1]):
                if not b['collide']:continue
                x,y,z=b['center'];sx,sy,sz=b['size']
                ax.add_patch(Rectangle((x-sx/2,y-sy/2),sx,sy,fc='#9ba7aa',ec='#6d7a80',alpha=.35,lw=.4))
        selected=[m for m in metrics if (m['mission'],m['scenario'])==case]
        for m in selected:
            folder=HERE/'results'/m['directory'];rows=read_rows(folder/'trace.csv');phy=read_rows(folder/'physics_trace.csv')
            ax.plot([float(r['x']) for r in rows],[float(r['y']) for r in rows],color=COLORS[m['mode']],alpha=.8,
                    lw=1.5,ls='-' if m['repetition']==1 else '--',label=MODES[m['mode']] if m['repetition']==1 else '_nolegend_')
            ax.scatter(float(phy[-1]['x']),float(phy[-1]['y']),c=COLORS[m['mode']],marker='o' if m['arrival_with_original_stopping_definition'] else 'x',s=28)
        scene=json.loads((HERE/'results'/selected[0]['directory']/'scene_geometry.json').read_text(encoding='utf-8'))
        ax.scatter(*scene['goal'],marker='*',s=90,color='#3b8b53',label='목표')
        if case[0]=='room':ax.set(xlim=(-1,12.8),ylim=(-3.7,3.7))
        elif case[0]=='lateral_goal':ax.set(xlim=(0,1.1),ylim=(-.15,1.2))
        else:ax.set(xlim=(.3,1.7),ylim=(-.4,.4))
        ax.set(title=title,xlabel='x [m]',ylabel='y [m]',aspect='equal');ax.grid(alpha=.16);ax.legend(fontsize=7)
    fig.savefig(HERE/'figures/routes.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(14,4),layout='constrained')
    for ax,axis_group,title in zip(axes,[['reverse'],['forward'],['left','right']],['정지 출발 후진','전진 참고','횡이동 참고']):
        for group in axis_group:
            pure=[r for r in responses if r['name'].startswith(group+'_') and not r.get('wz',0.) and (not r['vy'] if group in ['reverse','forward'] else not r['vx'])]
            magnitudes=sorted(set(abs(r['vx'] or r['vy']) for r in pure))
            values=[statistics.mean(r['directional_steady_speed_mps'] for r in pure if abs(r['vx'] or r['vy'])==v) for v in magnitudes]
            ax.plot(magnitudes,values,'o-',label=group)
        ax.axhline(.025,color='#777',ls=':',label='선정 속도 기준0.025')
        if axis_group==['reverse']:
            ax.axvline(.12,color='#147b9b',ls='--',label='최소 목표0.12');ax.axvline(.15,color='#b3613d',ls='--',label='공통 상한0.15')
        ax.set(title=title,xlabel='명령 크기 [m/s]',ylabel='명령 방향 정상구간 순속도 [m/s]');ax.grid(alpha=.2);ax.legend(fontsize=7)
    fig.savefig(HERE/'figures/response.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(13,7),layout='constrained')
    for index,mission in enumerate(['reverse_near','reverse_goal']):
        for mode in ['existing','reverse','preference']:
            m=next(v for v in metrics if v['mission']==mission and v['mode']==mode and v['repetition']==1)
            folder=HERE/'results'/m['directory'];rows=read_rows(folder/'trace.csv')
            goal_time=json.loads((folder/'result.json').read_text(encoding='utf-8'))['goal_time']
            rows=[r for r in rows if float(r['t'])>=goal_time]
            times=[float(r['t'])-goal_time for r in rows]
            axes[index,0].plot(times,[float(r['goal_distance']) for r in rows],color=COLORS[mode],label=MODES[mode])
            measured=[statistics.mean(float(r['vx']) for r in rows[max(0,j-4):j+1]) for j in range(len(rows))]
            axes[index,1].plot(times,[float(r['applied_vx']) for r in rows],color=COLORS[mode],lw=1,label=MODES[mode]+' 명령')
            axes[index,1].plot(times,measured,color=COLORS[mode],lw=1,ls='--',label=MODES[mode]+' 실제0.5s평균')
        axes[index,0].axhline(.25,color='#888',ls=':',label='Nav2허용오차0.25m')
        axes[index,0].set(title=['뒤0.45m · 목표 거리','뒤0.9m · 목표 거리'][index],ylabel='거리 [m]')
        axes[index,1].set(title=['뒤0.45m · 명령과 실제 속도','뒤0.9m · 명령과 실제 속도'][index],ylabel='몸 x속도 [m/s]')
        for ax in axes[index]:ax.set_xlabel('목표 명령 후 [s]');ax.grid(alpha=.2);ax.legend(fontsize=7)
    fig.savefig(HERE/'figures/rear_timeline.png',dpi=170);plt.close(fig)
    f=lambda x:f'{x:.2f}'
    table=''.join('<tr>'+''.join(f'<td>{html.escape(str(v))}</td>' for v in [g['title'],MODES[g['mode']],f"{g['arrived']}/{g['total']}",f"{g['strict_arrived']}/{g['total']}",f"{g['reverse_dominant']}/{g['total']}" if g['mission'].startswith('reverse_') else '—','—' if not g['elapsed_range'] else '–'.join(f(x) for x in g['elapsed_range']),f(g['max_stop_m']*100),g['envelope'],g['overlap']])+'</tr>' for g in groups)
    individual=''.join(f'<tr><td><a href="results/{m["directory"]}/verification.json">{m["directory"]}</a></td><td>{VERDICTS.get(m["verdict"],m["verdict"])}</td><td>{m["position_error_m"]:.3f}</td><td>{m["net_initial_body_displacement_m"][0]:.3f}</td><td>{math.degrees(m["max_heading_change_rad"]):.1f}</td><td>{m["rear_preference_active_s"]:.1f}</td><td><a href="results/{m["directory"]}/navigation.gif">영상</a></td></tr>' for m in metrics)
    short=[g for g in groups if g['mode']=='reverse' and g['mission']=='reverse_near'][0]
    long=[g for g in groups if g['mode']=='reverse' and g['mission']=='reverse_goal'][0]
    side=[g for g in groups if g['mode']=='reverse' and g['mission']=='lateral_goal'][0]
    preferred=[g for g in groups if g['mode']=='preference' and g['mission']=='reverse_goal'][0]
    secondary=[m for m in metrics if m['mode']=='reverse' and m['mission'] in ['room','lateral_goal']]
    secondary_rear=sum(m['rear_preference_active_s'] for m in secondary)
    lead=f"후진 선호＋저속 비용 구성의 도착: 뒤0.45m {short['arrived']}/2, 뒤0.9m {long['arrived']}/2, 옆1m {side['arrived']}/2. 발행된 후진 명령과 실제 후진·도착을 분리해 판정했습니다."
    text=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><title>Go2 후진 우선 MPPI 비교</title><style>body{{max-width:1400px;margin:35px auto;padding:0 20px;font:16px/1.7 "Malgun Gothic",sans-serif;color:#233a43;background:#f7fafb}}h1,h2{{line-height:1.3}}table{{border-collapse:collapse;width:100%;font-size:13px;background:white}}td,th{{padding:8px;border:1px solid #d6e0e4;text-align:left}}img{{max-width:100%}}a{{color:#066d98}}.lead{{padding:20px;background:#e0edf2;border-left:5px solid #167b9b}}code{{background:#e7edf0}}</style>
<h1>Go2 · 가까운 뒤쪽 목표의 후진 우선 MPPI</h1><p>2026-12-11 · Isaac Sim6.2.0 native PhysX CPU / 제공 Go2 RL 보행 정책 / Nav2 Jazzy1.3.14 / 실물 미접속</p><p class="lead">{lead}</p>
<p>본 비교24회, 후진 선호만의 분리 비교4회, v5 원래 후진 상한 참고4회입니다. 응답 측정은 별도68개 정지 초기화 조건(4개 native 세션)이며 개발 파일럿4회도 따로 보존했습니다. 서로 다른 목적의 실행을 성공률에 섞지 않습니다.</p>
<p>후진 선호만 구성의 뒤0.9m 도착은 {preferred['arrived']}/2, 엄격정지까지 통과한 후진 위주 도착은 {preferred['reverse_dominant']}/2입니다. 저속 응답 비용을 더한 구성과 분리해 보아야 합니다. 옆쪽·방 목표의 새 구성8회에서 후진 선호 활성 시간 합계는 {secondary_rear:.1f}초였습니다. 이 목표에서의 도착을 곧바로 후진 선호 기능의 효과로 세지 않습니다.</p>
<h2>같은 제약에서 비교한 결과</h2><table><tr><th>조건</th><th>구성</th><th>원래 도착·정지 기준</th><th>추가 최대정지5cm 통과 도착</th><th>후진 위주 도착</th><th>원래 기준 도착 시간 범위[s]</th><th>관측 최대 정지변위[cm]</th><th>형상 초과 샘플</th><th>겹침 샘플</th></tr>{table}</table>
<p>원래 도착 판정은 Nav2 성공·마지막1초 전체0명령·최종목표 오차≤0.35m·정지 순변위&lt;5cm이며 물리 사고가 없어야 합니다. Nav2 내부 위치 허용오차는0.25m입니다. 이번에는 0명령 전환 직전부터 끝까지 최대 변위≤5cm(2초 이상 관측)도 추가 검사합니다. 중간에6cm 움직였다 돌아오는 경우를 이 추가 기준에서 통과시키지 않습니다. 미도착 종료 시간을 완주 시간으로 비교하지 않습니다.</p>
<p>관측 최대 정지변위에는 미도착 실행도 포함합니다. 감시 중단 등으로 마지막0명령 관측이2초 미만이면 엄격 정지 판정은 미확인(null)이며, 작은 관측 변위만으로 정지 통과라 부르지 않습니다.</p>
<p>시간은 목표 발행부터 최종 정지 관측 끝까지의 <strong>시뮬레이션 시간</strong>입니다. 최초 허용오차 진입 시각이나 벽시계 실행 시간이 아니며, 공통 종료 후 관측 구간1.15초도 포함합니다. <code>navigation_elapsed_s</code>와 전체 시간은 개별 검증 파일에 따로 저장했습니다.</p>
<p>후진 위주 도착은 추가 정지 기준까지 통과하고, 목표 명령 시점 몸 좌표의 순후방 이동&gt;0.10m, 최대 방향 변화≤30°, 이동 명령 중 후진 비율≥70%인 경우입니다. 뒤0.45m 목표는0.25m 허용오차 때문에 약0.2m만 이동해도 도착할 수 있으므로, 실제 초기 거리와 최종오차·이동량을 개별 검증에 보존했습니다.</p>
<img src="figures/routes.png" alt="뒤쪽·옆쪽 목표와 방 배치의 전체 궤적"><p>실선1회·점선2회. 원은 원래 도착·정지 판정 통과, ×는 미도착이며 최종 물리 위치를 표시합니다. 선은 로봇 기준점 궤적으로 선 두께가 몸체 폭은 아닙니다.</p>
<img src="figures/rear_timeline.png" alt="뒤쪽 목표에서 명령과 실제 진행의 차이"><p>뒤쪽 목표의 첫 평가 반복입니다. 실제 속도는 몸 좌표 x속도의 뒤쪽0.5초 이동평균이며 시작 구간은 사용 가능한 표본만 사용합니다. 음수 명령이 이어져도 목표 거리가 계속 줄어드는 것은 아닙니다. 두 번째 반복과 최종 위치는 위 표와 개별 원시자료에 함께 보존했습니다.</p>
<h2>저속 응답 측정에서 확인한 점</h2><img src="figures/response.png" alt="정지 상태에서 명령 크기와 실제 진행 속도"><p>각 명령마다 로봇·정책을 초기화하고2초 정지,4초 명령,2초 정지를 수행했습니다. 마지막2초의 초기 몸 좌표 방향 순속도, 첫2초 반응, 정지 최대 변위,27개 충돌체의 전신 포함 여부를 원시 링크 pose로 독립 계산했습니다. 두 반복은 일부 완전히 결정적으로 같아 통계적 독립 표본으로 해석하지 않습니다.</p>
<p>정지 출발 후진−0.10m/s의 정상 순속도는 약0.005m/s,−0.12m/s에서는 약0.092m/s였습니다. 초기 그리드의 최소 유효 목표 명령은0.12m/s로 선정했습니다. 상한0.12 개발 파일럿에서는 최적화 출력이 임계 구간으로 약해져 정체했으므로, 다음으로 이미 측정된0.15m/s를 양쪽 공통 상한으로 개발 단계에서 선택했습니다. 원래0.10 상한은 별도 참고군이며 공통 상한의 vanilla와 혼동하지 않습니다.</p>
<p>이 응답은 필터링한 위치 추정값이 아니라 실제 PhysX 몸통 기준점 좌표로 계산했습니다. 현재 시뮬레이션의 작은 후진 명령 정체를 위치 추정에서 작은 이동을 놓친 현상으로 설명한 결과가 아닙니다. 실물 Go2의 위치 추정 및 SPORT 응답은 별도 검증 대상입니다.</p>
<p>회전·횡이동을 섞은 응답은 순수축 응답과 달랐습니다. 혼합 조건 일부의 최대 정지 이동은5cm를 넘었으므로 혼합 운동 전체가 정지 기준을 통과했다고 주장하지 않습니다. 순수축 응답을 합산한 동역학 모델을 식별한 것이 아니라, 효과가 작은 명령을 피하도록 보조 비용을 구성한 것입니다. 앞선 v5 연속 동작 후의 후진 응답과도 달라 과도응답·상태 이력에 민감할 수 있습니다. 실제 Go2 SPORT의 보편적인 deadband 측정이 아닙니다.</p>
<p>설치된 <a href="work/installed_motion_models.hpp">MPPI 예측 소스</a>의 Omni 모델은 가속도 한계로 제한한 명령 속도를 이후 예측 속도로 사용합니다. 이번에 측정한 Go2 저속 정체·회전 혼합 응답·보행 상태 이력을 식별한 모델이 아닙니다. 추가 비용은 후보의 선호를 바꿨으며 이 예측 모델을 교체하지 않았습니다. 따라서 후진 선호 활성화와 실제 후진·도착을 별개로 검증해야 합니다. 모델 불일치가 실패의 단독 원인임을 분리 입증한 실험은 아닙니다.</p>
<h2>실제로 바꾼 MPPI</h2><ul><li>실제 Nav2 C++ critic <a href="critic/go2_goal_motion.cpp">Go2GoalMotionCritic</a>을 pluginlib로 로드했습니다. 원래 MPPI와 같은 Omni 예측·2000후보·30×0.1s 예측을 유지합니다.</li><li>최종목표가 몸의 뒤±45°·거리1.2m 안이고, 현재 경로의 첫 진행 방향도 뒤쪽±60°일 때 후진 선호를 켭니다. 목표 위치 변경만 상태를 초기화하고, 재계획 yaw 변화는 새 목표로 보지 않습니다.</li><li>전진·옆이동·불필요한 회전과 시작 방향으로부터의 편차에 부가 비용을 주며, 후진을 강제로 적용하지 않습니다. 실측 최소 명령보다 이미 충분한 진행에는 감속 비용을 주지 않습니다.</li><li>명령 적용 <strong>전</strong> 예측 상태로 다음 명령의 참조를 정하고, 실제 목표 허용오차 안에서는 추가 비용을 먼저 끕니다. 출력 명령에 최소 속도를 후처리로 강제하지 않습니다.</li><li>단조 최선 목표 거리에서3초간4cm 새 진전이 없으면 그 목표에 대한 추가 비용을 해제합니다. 앞뒤 진동·일시적인 경로 방향 이탈로 감지 시간을 초기화하지 않습니다.</li><li>부가 비용은 후보마다최대20으로 제한하고 기존 전신 충돌 비용1,000,000을 유지했습니다. soft 비용이 후방 우회 성공을 보장하지는 않습니다.</li></ul>
<h2>공통 조건·분리 조건</h2><p>계획 bounds x[−0.53,0.38],y[−0.37,0.39]m와 각측3cm패딩, 실제27개 충돌체·질량·보행 정책을 유지했습니다. 방13.8×7.4m·테이블5·의자23의 배치는v5와 동일합니다. 벽만 담긴 정적 지도,5cm격자,inflation0.8m,721방향×6높이 PhysX raycast,같은 재계획＋추종 BT,같은120초 예산을 사용합니다.</p>
<p>공통 입력 한계는 전진0.30·후진0.15·옆0.20m/s,수평 속도 크기0.30m/s,회전0.70rad/s입니다. v5 원래 상한 참고군만 후진0.10입니다. 물리200Hz·명령10Hz·참값 평면 위치·무잡음 센서이며, 계산 중 물리가 기다립니다. BT의2Hz설정과 실제simtime당 경로 발행 주기는 다를 수 있어 실시간 성능 비교로 해석하지 않습니다.</p>
<p>각 단계의 명령 sequence와 새 callback 수신을 기록했지만, 새 명령이 반드시 바로 그 단계의 관측으로 계산됐다는 인과적 동기화까지 입증한 구조는 아닙니다. 같은 어댑터를 모든 구성에 사용했으며, 명령 age가0이라는 값만으로 이 동기화가 보장된다고 해석하지 않습니다.</p>
<p>이번 비교에 통로 앞 정렬 직접통과 실험은 포함하지 않았습니다. 이전v5의0/2 직접통과 결과는 역사적 참고이며, 새 성공률로 가져오지 않았습니다. 측정 전신범위 초과 감시는 패딩 이전의 고정 범위를 검사하므로, 그 중단을 곧바로 실제 장애물 충돌이나 Nav2 계획 실패로 분류하지 않습니다.</p>
<p>기존 MPPI의 두 번째 주통로 차단 실행은 한 물리 표본에서 뒤쪽 전신범위가 <strong>0.642mm</strong> 초과해 감시 중단됐습니다. 3cm 패딩 안이었고 장애물 형상 겹침은 없었습니다. 이 실행의 최종 도착 가능성은 미확인이며, 방 주행4/6 대6/6을 모두 Nav2 알고리즘 실패 차이로 설명하지 않습니다. 마지막0명령 관측도1.15초라 엄격 정지 판정은 미확인입니다. <a href="results/extent_diagnostics.json">해당 표본과 검증</a>을 보존했습니다.</p>
<img src="results/eval1_existing_room_baseline/scene.png" alt="기존 MPPI의 실제 native 방 장면과 기록된 궤적"><p>실제 native 시뮬레이터가 저장한 기본 방 장면입니다. 선은 기록된 로봇 기준점 궤적입니다. 사진의 치수를 실측한 방 복제는 아니며, 이전 실험의 추정 배치를 그대로 사용했습니다.</p>
<h2>개별 실행·실패까지 보존</h2><table><tr><th>검증·원시자료</th><th>판정</th><th>최종오차[m]</th><th>초기 몸 x 순이동[m]</th><th>최대 방향변화[deg]</th><th>후진 선호 활성[s]</th><th>영상</th></tr>{individual}</table>
<h2>검증과 한계</h2><p>정지시점 순변위와 최대 변위를 구분하고, 목표 경계0.251/0.26/0.25m·잘못된 후진 부호·잘못된 명령 적용 후 상태·경로 흔들림·소스 동결을 검사했습니다. 틀린 구현을 일부러 만든 두 mutation이 검사에서 거부되는지 확인했습니다. 실제 링크를200Hz로 독립 복원하며 종료·촬영 구간도 포함했습니다. 제어기를 더 조정하지 않고 실패를 그대로 집계했습니다.</p>
<p>공통 상한0.12의 기존/개선본과0.15 개선본 뒤쪽 파일럿은 실패했고,0.15 개선본 옆쪽 파일럿은 성공했습니다. 개발 실행은 최종32회와 분리합니다. 이 보고서는 전방향 목표 도달 완성·실제 SLAM/센서잡음·실물 SPORT·실시간 보장을 뜻하지 않습니다. 형상 겹침0은 접촉력 측정0과 같지 않습니다.</p>
<p><a href="protocol.json">동결 프로토콜</a> · <a href="controller_contract.json">공통 명령 계약</a> · <a href="results/study_summary.json">통합 집계</a> · <a href="results/release_audit.json">배포 검증</a> · <a href="quality_review_ko.md">검토 기록</a> · <a href="README_ko.txt">재현 안내</a> · <a href="delivery_manifest.json">파일 해시</a> · <a href="../navigation_mppi_v5/report.html">이전 보고서</a></p>
<p>API 근거: <a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/include/nav2_mppi_controller/critic_function.hpp">1.3.14 CriticFunction</a> · <a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/include/nav2_mppi_controller/critic_data.hpp">실제 goal·state 데이터 구조</a>. 배포 코드는 <a href="critic/goal_motion_core.hpp">코어</a>와 개별 실행의 source 사본을 확인하십시오.</p></html>'''
    (HERE/'report.html').write_text(text,encoding='utf-8');print(lead)

if __name__=='__main__':main()
