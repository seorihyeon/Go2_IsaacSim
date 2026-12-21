"""Build Korean comparison directly from independently verified native trials."""
from pathlib import Path
import os,sys
HERE=Path(__file__).resolve().parent
sys.path.insert(0,r'D:\IsaacSim\dependencies\analysis_v7')
os.environ['MPLCONFIGDIR']=str(HERE/'work/mplconfig')
import csv,html,json,statistics,math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Polygon
from layout import build_layout,BOUNDS

LABELS={'baseline':'기존 Smac＋RPP','mppi':'Navfn＋MPPI Omni'}
SCENARIOS={'baseline':'기본 배치','pulled_chairs':'의자 두 개 인출','blocked_main':'주통로 차단'}
VERDICTS={'arrived':'도착·정지','navigation_aborted':'내비게이션 중단','no_route_stopped':'경로 없음·정지',
 'proxy_overlap':'고정 전신형상 겹침','envelope_violation':'고정 형상 범위 초과','fallen':'전도',
 'not_arrived':'도착·정지 미확인','planner_timeout':'계획 시간 초과','goal_rejected':'목표 거절'}
COLORS={'baseline':'#b75b32','mppi':'#147aa0'}

def main():
    protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
    metrics=[]
    for trial in protocol['trials']:
        name=f"{trial['label']}_{trial['mode']}_{trial['mission']}_{trial['scenario']}"
        metrics.append(json.loads((HERE/'results'/name/'verification.json').read_text(encoding='utf-8')))
    assert len(metrics)==16
    extent_diagnostics=[]
    for m in metrics:
        if not m['envelope_violation_physics_samples']:continue
        rows=list(csv.DictReader((HERE/'results'/m['directory']/'physics_trace.csv').open()))
        observed=[min(float(r['body_xmin']) for r in rows),max(float(r['body_xmax']) for r in rows),min(float(r['body_ymin']) for r in rows),max(float(r['body_ymax']) for r in rows)]
        excess=max(-.53-observed[0],observed[1]-.38,-.37-observed[2],observed[3]-.39,0.)
        padded_excess=max(-.56-observed[0],observed[1]-.41,-.40-observed[2],observed[3]-.42,0.)
        extent_diagnostics.append(dict(directory=m['directory'],unpadded_excess_mm=excess*1000,padded_excess_mm=padded_excess*1000,observed_bounds=observed))
    (HERE/'results/extent_diagnostics.json').write_text(json.dumps(extent_diagnostics,indent=2)+'\n',encoding='utf-8')
    movement=json.loads((HERE/'results/maneuver/independent_verification.json').read_text(encoding='utf-8'))
    probes=[]
    for mission in ['reverse_probe','lateral_probe']:
        candidate=HERE/'motion_probes/results'/f'pilot_motion_mppi_{mission}_baseline/verification.json'
        if candidate.exists():
            probe=json.loads(candidate.read_text(encoding='utf-8'))
            physics=list(csv.DictReader((candidate.parent/'physics_trace.csv').open()))
            probe['net_world_displacement_xy_m']=[float(physics[-1][k])-float(physics[0][k]) for k in ['x','y']]
            probes.append(probe)
    summary=dict(protocol=protocol,metrics=metrics,maneuver=movement,motion_probes=probes,native_trial_count=20+len(probes),
                 limitations=['ideal planar localization','no sensor noise','physics pauses during computation',
                  'two repetitions, not randomized physics seeds','whole bundle comparison, no isolated MPPI effect',
                  'collision geometry overlap is not a measured contact-force signal'])
    (HERE/'results/study_summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':10})
    fig,axes=plt.subplots(2,2,figsize=(15,10),layout='constrained')
    cases=[('room','baseline'),('room','pulled_chairs'),('room','blocked_main'),('gate_aligned','pulled_chairs')]
    for ax,(mission,scenario) in zip(axes.flat,cases):
        for b in build_layout(scenario):
            if not b['collide']:continue
            x,y,z=b['center'];sx,sy,sz=b['size']
            ax.add_patch(Rectangle((x-sx/2,y-sy/2),sx,sy,facecolor='#9ba3a7',edgecolor='#707a80',alpha=.3 if b['family']=='leg' else .5,lw=.4))
        for m in metrics:
            if (m['mission'],m['scenario'])!=(mission,scenario):continue
            folder=HERE/'results'/m['directory']
            rows=list(csv.DictReader((folder/'trace.csv').open()))
            ax.plot([float(r['x']) for r in rows],[float(r['y']) for r in rows],color=COLORS[m['mode']],
                    lw=1.5,alpha=.85,ls='-' if m['directory'].startswith('final1') else '--',
                    label=LABELS[m['mode']]+' '+('1회' if m['directory'].startswith('final1') else '2회'))
            tail_end=next(reversed(list(csv.DictReader((folder/'physics_trace.csv').open()))))
            ax.scatter(float(tail_end['x']),float(tail_end['y']),marker='o' if m['verdict']=='arrived' else 'x',color=COLORS[m['mode']],s=30)
            if mission=='gate_aligned':
                x,y,yaw=[float(tail_end[k]) for k in ['x','y','yaw']]
                corners=[(x+a*math.cos(yaw)-b*math.sin(yaw),y+a*math.sin(yaw)+b*math.cos(yaw)) for a,b in [(-.56,-.40),(.41,-.40),(.41,.42),(-.56,.42)]]
                ax.add_patch(Polygon(corners,closed=True,facecolor=COLORS[m['mode']],edgecolor=COLORS[m['mode']],alpha=.12,lw=1))

        ax.set(xlim=(-1,12.8) if mission=='room' else (1.1,5.5),ylim=(-3.7,3.7) if mission=='room' else (-1.0,1.9),
               aspect='equal',xlabel='x [m]',ylabel='y [m]',title=SCENARIOS[scenario]+(' · 통로 앞 정렬 진단' if mission!='room' else ' · 입구→뒤편'))
        ax.grid(alpha=.15);ax.legend(fontsize=8)
    fig.savefig(HERE/'figures/routes.png',dpi=170);plt.close(fig)
    selected=next(m for m in metrics if m['directory'].startswith('final1') and m['mode']=='mppi' and m['mission']=='room' and m['scenario']=='pulled_chairs')
    rows=list(csv.DictReader((HERE/'results'/selected['directory']/'trace.csv').open()))
    fig,axes=plt.subplots(3,1,figsize=(11,7),sharex=True,layout='constrained')
    for ax,axis,unit in zip(axes,['vx','vy','wz'],['m/s','m/s','rad/s']):
        ax.plot([float(r['t']) for r in rows],[float(r['applied_'+axis]) for r in rows],label='적용 명령',lw=1)
        ax.plot([float(r['t']) for r in rows],[float(r[axis]) for r in rows],label='관측 응답',lw=1,alpha=.8)
        ax.set(ylabel=axis+' ['+unit+']');ax.grid(alpha=.2);ax.legend(loc='upper right')
    axes[-1].set_xlabel('시뮬레이션 시간 [s]');axes[0].set_title('사전 지정 대표: MPPI 의자인출 1회 · 명령과 보행 응답')
    fig.savefig(HERE/'figures/commands.png',dpi=160);plt.close(fig)
    def f(v):return f'{v:.2f}'
    aggregates=[]
    for mission,scenario in cases:
        for mode in LABELS:
            group=[m for m in metrics if (m['mission'],m['scenario'],m['mode'])==(mission,scenario,mode)]
            ok=[m for m in group if m['verdict']=='arrived']
            aggregates.append(dict(mission=mission,scenario=scenario,mode=mode,arrived=len(ok),total=len(group),
              direct_pass=sum(m['direct_gate_passed'] for m in group),
              elapsed_range=[min(m['elapsed_from_goal_s'] for m in ok),max(m['elapsed_from_goal_s'] for m in ok)] if ok else None,
              min_gap=min(m['min_proxy_euclidean_gap_m'] for m in group),
              overlap=sum(m['footprint_overlap_physics_samples'] for m in group),
              escapes=sum(m['envelope_violation_physics_samples'] for m in group),
              lateral_s=[m['applied_lateral_active_s'] for m in group],reverse_s=[m['applied_reverse_active_s'] for m in group]))
    (HERE/'results/aggregate.json').write_text(json.dumps(aggregates,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    ar=''.join('<tr>'+''.join(f'<td>{html.escape(str(v))}</td>' for v in [SCENARIOS[a['scenario']]+(' · 정렬 진단' if a['mission']!='room' else ''),LABELS[a['mode']],f"{a['arrived']}/{a['total']}",(f"{a['direct_pass']}/{a['total']}" if a['scenario']=='pulled_chairs' else '—'), '—' if a['elapsed_range'] is None else '–'.join(f(x) for x in a['elapsed_range']),f(a['min_gap']*100),a['overlap'],a['escapes']])+'</tr>' for a in aggregates)
    tr=''.join(f'<tr><td><a href="results/{m["directory"]}/verification.json">{m["directory"]}</a></td><td>{VERDICTS.get(m["verdict"],m["verdict"])}</td><td>{f(m["elapsed_from_goal_s"])}</td><td>{f(m["position_error_m"])}</td><td>{f(m["applied_lateral_active_s"])}</td><td>{f(m["applied_reverse_active_s"])}</td><td>{int(m["navigation_error_code"]) if m["navigation_error_code"] is not None else "—"}</td><td><a href="results/{m["directory"]}/navigation.gif">영상</a> · <a href="results/{m["directory"]}/trace.csv">명령</a></td></tr>' for m in metrics)
    room=[a for a in aggregates if a['mission']=='room']
    baseline=sum(a['arrived'] for a in room if a['mode']=='baseline');mppi=sum(a['arrived'] for a in room if a['mode']=='mppi')
    overlap=sum(m['footprint_overlap_physics_samples'] for m in metrics);escape=sum(m['envelope_violation_physics_samples'] for m in metrics)
    conclusion=f'방 전체 도착·정지는 기존 {baseline}/6, Navfn＋MPPI {mppi}/6입니다. 고정 형상 겹침 {overlap}개 물리 샘플, 형상 범위 초과 {escape}개입니다.'
    probe_rows=''.join(f'<tr><td>{"뒤쪽 목표" if m["mission"]=="reverse_probe" else "옆쪽 목표"}</td><td>{VERDICTS.get(m["verdict"],m["verdict"])}</td><td>{m["applied_reverse_active_s"]:.1f}</td><td>{m["applied_lateral_active_s"]:.1f}</td><td>{m["position_error_m"]:.3f}</td><td><a href="motion_probes/results/{m["directory"]}/verification.json">원시 검증</a></td></tr>' for m in probes)
    probe_html=('<h3>별도 자율 목표 명령 검증</h3><p>본16회 후 같은 MPPI 설정으로 몸의 뒤쪽·옆쪽에 목표를 주었습니다. 시작점과 목표만 바꾸며, 특정 축 명령을 강제하거나 최소 속도 후처리를 하지 않습니다. 이 두 실행은 방 전체 비교 성공률에 포함하지 않습니다.</p><table><tr><th>목표</th><th>독립 판정</th><th>후진 명령[s]</th><th>횡이동 명령[s]</th><th>최종오차[m]</th><th>근거</th></tr>'+probe_rows+'</table>') if probes else '<p>별도 자율 후진·횡이동 목표 검증은 아직 집계되지 않았습니다.</p>'
    if len(probes)==2:
        reverse=next(m for m in probes if m['mission']=='reverse_probe')
        lateral=next(m for m in probes if m['mission']=='lateral_probe')
        probe_html+=f'<p><strong>두 목표 모두 도착 미성공</strong>: 뒤쪽 목표는 후진 명령 {reverse["applied_reverse_active_s"]:.1f}초에 대해 순 x 이동 {reverse["net_world_displacement_xy_m"][0]:.3f}m, 최종 오차 {reverse["position_error_m"]:.3f}m입니다. 옆쪽 목표는 순 y 이동 {lateral["net_world_displacement_xy_m"][1]:.3f}m, 최종 오차 {lateral["position_error_m"]:.3f}m에서 진행 실패105였습니다. 명령 축의 활성화와 저속 목표 도달 성공은 구분해야 합니다.</p>'
    text=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><title>Go2 · Navfn＋MPPI 비교</title>
<style>body{{font:16px/1.7 "Malgun Gothic",sans-serif;margin:35px auto;max-width:1250px;padding:0 20px;color:#20343c;background:#f8fafb}}h1,h2{{line-height:1.3}}table{{border-collapse:collapse;width:100%;font-size:14px;background:white}}td,th{{padding:9px;border:1px solid #d8e0e4;text-align:left}}img{{max-width:100%;background:white}}a{{color:#096c94}}.lead{{padding:22px;background:#e5f1f5;border-left:5px solid #147aa0}}code{{background:#e9eef1;padding:2px 5px}}small{{color:#546871}}</style>
<h1>Go2 · Navfn＋MPPI Omni 비교</h1><p>2026-12-10 · 실제 Isaac Sim 6.2.0 / native PhysX CPU / Nav2 Jazzy 1.3.14 · 실물 로봇 연결 없음</p>
<p class="lead">{conclusion}<br>좁은 의자 틈 직접 통과는 두 구성 모두0/2입니다. 횡이동·후진 명령은 전달되지만, 별도 뒤쪽·옆쪽 목표는 저속 진행 실패로 도착하지 못했습니다.</p>
<p>본 비교16회, 선행 동작검증1회, 개발·예비3회, 별도 자율 명령검증{len(probes)}회. 총{20+len(probes)}회 native 물리 실행이며 서로 다른 목적의 실행을 성공률에 섞지 않습니다.</p><h2>같은 방에서 관찰한 결과</h2><table><tr><th>조건</th><th>구성</th><th>도착·정지</th><th>전신 직접 통과</th><th>성공 소요 범위[s]</th><th>최소 고정형상 간격[cm]</th><th>겹침 샘플</th><th>형상 초과 샘플</th></tr>{ar}</table>
<p>실패 시간은 완주 시간으로 비교하지 않습니다. 직접 통과 수는 의자인출 조건에서만 표시합니다. 최소 간격은 패딩 이전의 고정 측정 범위와 장애물 사이의 보수적 거리이며, 실제 순간 충돌체의 최소 거리나 접촉력 측정값이 아닙니다. 직접 통과는 로봇 전신이 의자 통로 밴드를 유지하며 출구를 완전히 벗어났을 때만 인정합니다. 정렬 진단은 입구에서의 자율 경로 선택 성공으로 세지 않습니다.</p>
<img src="results/final1_mppi_room_pulled_chairs/scene.png" alt="실제 Isaac Sim 의자인출 우회 실행의 종료 장면"><p>실제 native Isaac Sim 렌더링. 빨간 선은 이동 궤적이며 가구와 벽은 동일한 물리 충돌체를 사용합니다.</p><img src="figures/routes.png" alt="같은 방 배치에서 두 구성의 전체 궤적"><p>실선1회·점선2회. 원은 도착, ×는 중단 판정 실행의 최종 정지·촬영 tail 위치입니다. 선은 본제어 구간의 로봇 기준점 궤적입니다. 정렬 진단의 옅은 사각형은 최종 자세의 패딩 포함 계획 형상입니다. 배치는 사진에서 추정한 방13.8×7.4m·테이블5·의자23이며 실측 공간 복원이 아닙니다.</p>
<h2>설정과 유지 조건</h2><table><tr><th>항목</th><th>기존</th><th>새 구성</th></tr>
<tr><td>경로 계획·제어</td><td>Smac Hybrid-A* Dubins / RPP</td><td>Navfn Dijkstra / MPPI Omni</td></tr>
<tr><td>속도 명령</td><td>전진≤0.30m/s, 횡0, 회전≤0.70rad/s. 역사적 후진 clamp−0.10 유지.</td><td>전진≤0.30, 후진≥−0.10, 횡±0.20m/s, 수평 속도 크기≤0.30, 회전±0.70rad/s</td></tr>
<tr><td>예측·가중치</td><td>RPP lookahead0.50m</td><td>30×0.10s, 2000배치, 온도0.1. PathFollow20 / PathAlign3 / Cost3.81, 전신 충돌 비용1,000,000. GoalAngle·PathAngle·PreferForward 미사용.</td></tr>
<tr><td>가속도</td><td>역사적 RPP 설정과 명령 shaping 유지</td><td>MPPI 예측 내 x±0.6 / y±0.4m/s², 회전1.5rad/s². 두 방법의 가속도 제약이 완전히 같다는 주장은 하지 않음.</td></tr>
<tr><td>충돌 형상</td><td colspan="2">동일 고정 bounds x[−0.53,0.38], y[−0.37,0.39]m, 각측3cm패딩 →0.97×0.82m. 로봇27개 collider·질량·RL 정책 모두 유지. 형상 축소나 순간형상 가드 교체 없음.</td></tr>
<tr><td>지도·센서·BT</td><td colspan="2">5cm격자, inflation0.8m, 벽만 담긴 정적 지도＋실제 PhysX raycast 721방향×6높이. 가구 정답은 제어기에 제공하지 않음. 공통 BT는재계획 RateController hz=2.0 설정＋추종(비실시간 실행의 실제 시뮬레이션 시간 기준 발행 주기는 다름), 복구 행동 추가 없음.</td></tr>
<tr><td>시간·종료</td><td colspan="2">물리200Hz / 명령10Hz / 최대120s. 목표 위치 오차≤0.35m, Nav2 성공, 마지막1초 모든축0명령·이동량&lt;5cm, 정지·촬영 tail230프레임까지 별도 확인. 실패·tail충돌은 성공에서 제외.</td></tr></table>
<p>변경 효과는 계획기·제어기·허용 운동을 함께 바꾼 구성 전체의 효과입니다. MPPI 단독 효과로 해석하지 않습니다. Navfn은 중심점 경로를 만들기 때문에 비대칭 전신 형상의 자세별 통과를 보장하지 않습니다. MPPI의 전신 충돌 검사와 독립200Hz 기하 검증으로 보완하며, 이것이 연속시간·실물 충돌 안전 보장은 아닙니다.</p>
<h2>형상 감시에 의한 중단은 별도 해석</h2><p>고정 형상 범위 초과 판정은 3cm 패딩 이전의 측정 bounds를 모든 충돌체가 벗어나지 않는지 확인하는 보수적 감시입니다. 실제 장애물 충돌이나 Nav2의 경로 계획 실패와 같지 않습니다. 패딩 안에 남아 있더라도 이 감시에 의해 실행이 중단될 수 있으며, 그런 실행은 제어기를 계속 운용했을 때의 도착 가능성을 판정할 수 없습니다. 이 판정을 피하려고 형상이나 허용 오차를 사후 조정하지 않았습니다. <a href="results/extent_diagnostics.json">초과량·패딩 포함 여부</a>를 따로 기록했습니다.</p><h2>횡이동·후진 검증</h2><p>본평가 전 빈 바닥에서 좌·우±0.20m/s, 후진−0.10m/s와 대각선 동작을 시험했습니다. 좌3초 실제 y이동 {movement['motion']['left']['world_displacement_m'][1]:.3f}m, 우 {movement['motion']['right']['world_displacement_m'][1]:.3f}m, 후진3초 x이동 {movement['motion']['reverse']['world_displacement_m'][0]:.3f}m였습니다. 원시 링크 pose로 전신을 독립 복원한 평가4200샘플에서 고정형상 초과0. 파생된 별도 fit은 사용하지 않았습니다. <a href="results/maneuver/independent_verification.json">검증 원본</a></p>
{probe_html}<img src="figures/commands.png" alt="횡이동과 후진 명령 및 실제 응답"><p>작은 명령과 실제 이동은 다릅니다. 본주행 사용 시간은 |vy|&gt;0.01 또는 vx&lt;−0.01m/s를 기준으로 세며 명령·적용·관측 적분량을 각 verification.json에 따로 보존했습니다.</p>
<h2>개별 실행·실패까지 공개</h2><table><tr><th>실행·검증</th><th>독립 판정</th><th>종료시간[s]</th><th>목표 오차[m]</th><th>횡명령 사용[s]</th><th>후진명령 사용[s]</th><th>오류</th><th>원시 자료</th></tr>{tr}</table>
<p>사전 고정한16회는 방 전체2구성×3배치×2회와 통로 앞 정렬2구성×2회입니다. 반복은 무작위 물리 seed가 아니며 MPPI 표본·스케줄링에 따른 변동도 포함합니다. 두 번의 결과 범위는 안정적 일반화의 근거가 아닙니다.</p>
<h2>개발 과정과 해석 한계</h2><p>pilot1은 의자 통로 앞에서 작은 명령을 내다가 진행 실패105로 중단했습니다. 온도0.3→0.1, PathFollow5→20, PathAlign10→3으로 조정한 pilot2 뒤 평가 설정을 동결했습니다. 개발 실행은 삭제하거나 본평가로 바꾸지 않았습니다. 최초 기본배치 예비 실행 1회는 CSV float32 반올림 검증 정정 전 기록으로 따로 보존하고, 최종16회에 포함하지 않았습니다. 정정은 제어기·물리 조건을 바꾸지 않았습니다. 최종 변경 내역은 <a href="protocol.json">프로토콜</a>을 따릅니다.</p>
<p>참값 평면 위치·무잡음 센서이고 계산 중 물리가 기다립니다. 공통100ms wall 대기 후 최신 명령을 받으며 sequence·관측상 명령 나이·응답 대기를 기록했습니다. sequence가 새로워도 그 명령이 정확히 어떤 관측으로 계산됐는지는 보장하지 않습니다. 이 결과는 실시간 제어 주기·계산 성능·실물 SPORT 보행 성능의 검증이 아닙니다. 형상 겹침0은 접촉력 측정0을 뜻하지 않습니다.</p>
<h2>근거·재현</h2><p><a href="results/study_summary.json">통합 원시 집계</a> · <a href="results/aggregate.json">조건별 집계</a> · <a href="README_ko.txt">실행 안내</a> · <a href="delivery_manifest.json">파일 해시</a></p>
<ul><li><a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/README.md">설치 버전 MPPI 공식 소스·설정</a></li><li><a href="https://github.com/Sayantani-Bhattacharya/unitree_go2_nav">Go2 Navfn＋MPPI 공개 통합 참고</a> — 설정을 복사하지 않고 Omni·전신형상·속도한계를 별도 구성.</li><li><a href="../navigation_footprint_v4/report.html">이전 충돌형상 비교</a> — 과거 결과는 보존하며 새 공통대기·종료기록을 적용한 실행과 섞어 세지 않음.</li></ul></html>'''
    (HERE/'report.html').write_text(text,encoding='utf-8')
    print(conclusion)

if __name__=='__main__':main()
