"""Render observed native results; never infer successful navigation from a plan."""
from pathlib import Path
from collections import Counter
import csv
import html
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from layout import SCENARIOS

HERE=Path(__file__).resolve().parent
FIG=HERE/'figures';FIG.mkdir(exist_ok=True)
metrics=json.loads((HERE/'results/final_verification.json').read_text(encoding='utf-8'))
assert len(metrics)==6
names={'baseline':'기본 배치','pulled_chairs':'의자 2개 인출','blocked_main':'주통로 차단'}
conditions={'baseline':'중앙 목 부분 1.19m',
            'pulled_chairs':'의자 두 개를 각각 15cm 인출 → 중앙 0.89m',
            'blocked_main':'중앙에 0.8×1.1m 카트형 장애물 추가'}
outcomes={'arrived':'도착','no_route_stopped':'경로 없음·정지','planner_timeout':'계획 시간 초과',
          'navigation_aborted':'내비게이션 중단','proxy_overlap':'대체 형상 겹침','fallen':'전도',
          'goal_rejected':'목표 거절','not_arrived':'미도착'}
routes={'central_aisle':'중앙 분기점 통과','outer_aisle':'외곽 분기점 통과','not_reached_gate':'분기점 미통과','other':'기타 위치 통과'}
plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':10})
fig,axes=plt.subplots(3,1,figsize=(14,19),layout='constrained')
for ax,scenario in zip(axes,SCENARIOS):
    scene=json.loads((HERE/'results'/f'final1_{scenario}'/'scene_geometry.json').read_text())
    for b in scene['components']:
        x,y,z=b['center'];sx,sy,sz=b['size']
        color=('#d87756' if b['family']=='blocker' else '#829b94' if b['family'] in ['seat','back']
               else '#b6b5ac' if b['family']=='desktop' else '#7d8585')
        ax.add_patch(Rectangle((x-sx/2,y-sy/2),sx,sy,facecolor=color,alpha=.7,edgecolor='#67706d',lw=.4))
    for repeat,color in [(1,'#b83737'),(2,'#414fad')]:
        name=f'final{repeat}_{scenario}'
        with (HERE/'results'/name/'trace.csv').open() as f:rows=list(csv.DictReader(f))
        m=next(m for m in metrics if m['directory']==name)
        ax.plot([float(r['x']) for r in rows],[float(r['y']) for r in rows],color=color,lw=1.8,
                label=f'{repeat}회 실제 궤적 · {outcomes[m["verdict"]]}')
        ax.scatter(float(rows[-1]['x']),float(rows[-1]['y']),s=32,color=color,
                   marker='o' if m['verdict']=='arrived' else 'X',zorder=8)
    ax.scatter(*scene['start'],color='#297db0',s=45,label='입구 안쪽 시작',zorder=9)
    ax.scatter(*scene['goal'],color='#25865d',s=100,marker='*',label='뒤편 목적지',zorder=9)
    ax.axvline(scene['route_cross_x'],color='#777777',ls=':',lw=.7)
    bounds=scene['bounds']
    ax.set(xlim=(bounds[0]-.25,bounds[1]+.25),ylim=(bounds[2]-.25,bounds[3]+.25),aspect='equal',
           title=names[scenario]+' · '+conditions[scenario],xlabel='x [m] · 입구 → 뒤편',ylabel='y [m]')
    ax.grid(alpha=.15);ax.legend(loc='lower left',fontsize=9,ncol=2)
fig.savefig(FIG/'trajectories.png',dpi=140);fig.savefig(FIG/'trajectories.svg');plt.close(fig)

def span(group,key,digits=2):
    values=[m[key] for m in group]
    return f'{min(values):.{digits}f}–{max(values):.{digits}f}'

summary='';details='';per_trial=''
for scenario in SCENARIOS:
    group=[m for m in metrics if m['scenario']==scenario]
    count=Counter(m['verdict'] for m in group)
    verdict=' / '.join(f'{outcomes[k]} {v}회' for k,v in count.items())
    arrived=[m for m in group if m['verdict']=='arrived']
    time=span(arrived,'elapsed_from_goal_s',1)+'초' if arrived else '—'
    route=' / '.join(f'{i+1}회 {routes[m["route_kind"]]}' for i,m in enumerate(group))
    summary+=f'<tr><th>{names[scenario]}</th><td>{verdict}</td><td>{route}</td><td>{time}</td><td>{span(group,"path_length_m")}m</td><td>{span(group,"min_proxy_euclidean_gap_m",3)}m</td></tr>'
    for i,m in enumerate(group,1):
        per_trial+=f'<tr><td>{names[scenario]} {i}회</td><td>{outcomes[m["verdict"]]}</td><td>{m["elapsed_from_goal_s"]:.1f}</td><td>{m["position_error_m"]:.3f}</td><td>{m["path_length_m"]:.2f}</td><td>{m["min_proxy_euclidean_gap_m"]:.3f}</td><td>{m["navigation_error_code"]:.0f}</td></tr>'
    evidence=''
    for repeat in [1,2]:
        folder=f'final{repeat}_{scenario}'
        evidence+=f'<p>{repeat}회: <a href="results/{folder}/trace.csv">10Hz 명령·실제 위치</a> · <a href="results/{folder}/physics_trace.csv">200Hz 물리 궤적</a> · <a href="results/{folder}/scene_geometry.json">가구 치수</a> · <a href="results/{folder}/sensor_audit.json">센서 대조</a> · <a href="work/{folder}_nav2.log">Nav2 로그</a> · <a href="results/{folder}/result.json">실행기 원시 요약</a></p>'
    details+=f'''<section><h2>{names[scenario]}</h2><p>{conditions[scenario]} · {verdict}.</p>
    <p class="meta">빨간 선은 실제 이동, 파란 선은 마지막 계획입니다. 계획선이 목적지까지 이어져 있어도 실제 도착을 뜻하지 않습니다.</p>
    <img loading="lazy" src="results/final1_{scenario}/scene.png" alt="{names[scenario]} 실제 Isaac Sim 최종 장면">
    <details><summary>1회 실제 물리 주행 애니메이션</summary><img loading="lazy" src="results/final1_{scenario}/navigation.gif" alt="실제 렌더링 주행"></details>
    <details><summary>2회 실제 물리 주행 애니메이션</summary><img loading="lazy" src="results/final2_{scenario}/navigation.gif" alt="두 번째 실제 렌더링 주행"></details>{evidence}</section>'''

counts=Counter(m['verdict'] for m in metrics)
count_text=' / '.join(f'{outcomes[k]} {v}회' for k,v in counts.items())
overlap=sum(m['footprint_overlap_physics_samples'] for m in metrics)
falls=sum(m['fallen_physics_samples'] for m in metrics)
audits=[json.loads((HERE/'results'/m['directory']/'sensor_audit.json').read_text()) for m in metrics]
ray_error=max(c['max_native_ray_error_m'] for a in audits for c in a['cases'])
baseline=[m for m in metrics if m['scenario']=='baseline']
blocked=[m for m in metrics if m['scenario']=='blocked_main']
blocked_arrived=[m for m in blocked if m['verdict']=='arrived']
comparison=''
if all(m['verdict']=='arrived' and m['route_kind']=='central_aisle' for m in baseline) and len(blocked_arrived)==2:
    extra=sum(m['path_length_m'] for m in blocked_arrived)/2-sum(m['path_length_m'] for m in baseline)/2
    dt=sum(m['elapsed_from_goal_s'] for m in blocked_arrived)/2-sum(m['elapsed_from_goal_s'] for m in baseline)/2
    comparison=f'<p>기본 배치는 중앙 통로, 차단 배치는 외곽 통로로 각각 두 번 도착했습니다. 차단 시 평균 경로는 {extra:+.2f}m, 평균 도착 시간은 {dt:+.1f}초 달라졌습니다. 같은 출발·목적지와 제어 설정에서 측정한 값입니다.</p>'
else:
    comparison='<p>도착 여부와 실제 분기 경로를 조건별로 분리했습니다. 목적지까지 도착하지 않은 실행을 우회 성공으로 세지 않았습니다.</p>'
failures=[m for m in metrics if m['verdict']!='arrived']
failure_note=''
if failures:
    failure_note='<h2>도착하지 못한 실행</h2><ul>'+''.join(
        f'<li>{html.escape(m["directory"])}: {outcomes[m["verdict"]]}, Nav2 코드 {m["navigation_error_code"]:.0f}, 최종 목적지 거리 {m["position_error_m"]:.3f}m. <a href="work/{m["directory"]}_nav2.log">원시 로그</a>.</li>' for m in failures)+'</ul><p>실패를 지우거나 조건별로 설정을 바꾸지 않았습니다. 104 제어 실패, 205 현재 위치 점유 판정, 208 계획기의 경로 없음, 207 계획 시간 초과는 다른 결과입니다. 현재 고정 설정의 결과이며 공간의 기하학적 통과 불가능성이나 실물 Go2의 한계로 일반화하지 않습니다.</p>'
    diagnosis_path=HERE/'results/outcome_diagnosis.json'
    if diagnosis_path.exists():
        diagnostics=json.loads(diagnosis_path.read_text(encoding='utf-8'))
        cases=[d for d in diagnostics if d['verdict']!='arrived']
        patience=sum(d['controller_patience_exceeded'] for d in cases)
        no_path=sum(d['planner_no_valid_path'] for d in cases)
        occupied=sum(d['planner_start_occupied'] for d in cases)
        failure_note+=f'<p>실제 로그에서 RPP 충돌 예측 경고 후 제어 대기 한도를 넘은 실행 {patience}회, 계획기의 no valid path 실행 {no_path}회, Start occupied 실행 {occupied}회를 확인했습니다. 외곽으로 향하는 계획이 있더라도 실제 주행·재계획이 이어져 목적지까지 도착한다는 보장은 없었습니다. costmap 셀 스냅샷은 저장하지 않아 격자화·방향 이산화·부분 관측·추종 편차의 영향을 개별적으로 확정하지 않습니다. 현재 행동 트리는 재계획과 추종만 수행하며 후진·회전 등의 복구 동작은 없습니다. <a href="results/outcome_diagnosis.json">실행별 최종 위치·계획·로그 근거</a>.</p>'

body=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>사진 유사 공간 · Go2 내비게이션 비교</title><style>
body{{margin:0;background:#f0f3f2;color:#27352f;font:16px/1.85 "Malgun Gothic",sans-serif}}main{{max-width:1120px;margin:auto;background:white;padding:36px}}h1{{font-size:30px;line-height:1.45}}h2{{font-size:23px;margin-top:32px}}.result{{background:#eaf3ee;border-left:5px solid #398269;padding:18px 23px}}.meta{{color:#63766b;font-size:14px}}.scroll{{overflow:auto}}table{{width:100%;border-collapse:collapse;font-size:14px}}th,td{{text-align:left;border-bottom:1px solid #d4dfd8;padding:10px 8px}}thead{{background:#eef4f0}}img{{max-width:100%;height:auto}}a,summary{{color:#246e63}}summary{{cursor:pointer;padding:9px 0}}section{{border-top:1px solid #dde5df;margin-top:30px}}code{{overflow-wrap:anywhere;font-size:14px}}</style><main>
<p class="meta">2026-12-10 · Isaac Sim 6.2.0 native PhysX · Go2 제공 RL 보행 정책 · Nav2 Jazzy 1.3.14</p>
<h1>사진과 비슷한 가구 배치에서<br>입구 → 뒤편 목적지까지 이동</h1>
<div class="result">3개 정적 배치 × 2회, 총 6회: <strong>{count_text}</strong>.<br>
200Hz 기록의 보수적 대체 형상 겹침 {overlap}표본, 전도 기준 초과 {falls}표본.</div>
<p>사진 속 앞쪽 작은 테이블, 중앙 긴 테이블, 뒤편 테이블 군, 주변 의자와 유리 벽을 참고해 연습 공간을 만들었습니다.
방은 약 13.8×7.4m, 테이블 5개와 의자 23개입니다. <strong>사진의 실측 치수와 카메라 보정값이 없어 추정한 배치</strong>이며, 실제 공간을 정밀 복원한 모델은 아닙니다.</p>
<details><summary>사용자 제공 참고 사진</summary><img src="photo_reference.png" alt="사용자 제공 가구 배치 참고 사진"></details>
<h2>동일한 제어 설정에서의 비교</h2><div class="scroll"><table><thead><tr><th>조건</th><th>실행 결과</th><th>x=3.3m 분기점</th><th>도착 시간</th><th>이동 거리</th><th>최소 형상 간격</th></tr></thead><tbody>{summary}</tbody></table></div>
<p class="meta">시간은 목표 전송 이후 시뮬레이션 시간으로, 로딩 시간이나 실시간 처리 성능을 뜻하지 않습니다. 이동 거리는 초기 안정화·최종 정지를 포함한 10Hz 실제 위치의 누적 거리입니다. 각 범위는 두 번의 관측 최솟값–최댓값이며 통계적 성공률 추정이 아닙니다.</p>
{comparison}
<h2>실제 주행 궤적</h2><p>빨강·파랑은 각각 1·2회의 실제 물리 궤적입니다. 점선 x=3.3m에서 중앙(y=0.2–1.1m)과 외곽(y&lt;−2.2m) 통과를 구분합니다.</p>
<img src="figures/trajectories.png" alt="세 조건 두 번씩 실제 위치 궤적"><p><a href="figures/estimated_layout.png">주행 전 추정 배치도</a> · <a href="figures/trajectories.svg">벡터 궤적 그림</a></p>
{failure_note}
<h2>조건과 검증 범위</h2><ul>
<li>출발은 입구 <strong>안쪽</strong> (0, 2.2)m, 목적지는 뒤편 (11.65, −2.75)m입니다. 방 밖에서 출입문을 통과하는 시험은 아닙니다. 최종 방향은 자유입니다.</li>
<li>의자 인출: 통로 양쪽 의자 두 개를 각각 15cm 빼 중앙 목 폭을 1.19→0.89m로 줄였습니다. 주통로 차단: 같은 중앙 목에 0.8×1.1m 카트형 고정 장애물을 추가했습니다. 모두 주행 시작 전에 배치를 바꾸었습니다. 주행 중 움직이는 사람·의자는 포함하지 않았습니다.</li>
<li>물리 200Hz, 명령 10Hz. Smac Hybrid-A*와 Regulated Pure Pursuit, 5cm 격자, 최소 계획 회전 반경 0.45m. 명령 상한은 전진 0.3m/s, 후진 0.1m/s, 회전 0.7rad/s입니다. 보수적인 1.0×0.64m 평면 대체 형상과 0.08m 패딩을 동일하게 사용했습니다.</li>
<li>가구 위치를 정답 지도로 주지 않았습니다. 정적 지도에는 방 경계만 있고 가구는 실제 PhysX 광선 충돌 관측으로 전달했습니다. 721방향 × 6높이(0.12/0.16/0.32/0.46/0.62/0.75m)의 가장 가까운 자기 몸체 외 충돌을 방향별 최솟값으로 투영합니다.</li>
<li>운영상 높이 0.05–0.85m 영역을 장애물로 다루어 테이블 아래로 들어가지 않도록 했습니다. 이 높이는 Go2 몸통 높이의 주장이 아닙니다. 탁자 상판·좌판·등받이·4/5cm 다리·낮은 가로대를 물리 부품으로 구성했습니다.</li>
<li>정확한 시뮬레이션 위치·방향, 무잡음, 이상적인 자기 몸체 제거를 사용합니다. 유리 벽은 고체 충돌체와 알려진 경계입니다. 실제 L1의 유리 투과·반사, 장착 위치의 가림, 모든 높이의 가는 다리 감지를 검증한 것은 아닙니다.</li>
<li>연산 중 물리를 대기시키므로 실시간 성능을 검증하지 않습니다. Go2 제공 RL 보행 정책은 실제 기체의 SPORT 펌웨어와 동등하다고 확인되지 않았습니다. 실물 연결·명령 전송은 하지 않았습니다. DeePC는 사용하지 않은 내비게이션 시험입니다.</li></ul>
<h2>결과를 어떻게 확인했는가</h2><p>실행기의 도착 표기만 사용하지 않았습니다. 목적지 거리 0.35m 이내, Nav2 성공 상태와 0 명령이 11표본·1초간 유지되고 그동안 실제 이동이 5cm 미만인지 확인했습니다. 10Hz 관측을 해당 200Hz 물리 위치와 대조했습니다.
별도의 다각형 클리핑·거리 계산으로 전 구간 형상 겹침과 간격을 재계산했습니다. 이는 발별 접촉력 측정이 아닙니다.</p>
<p>네이티브 센서와 독립 광선–상자 교차 계산을 두 빔 위상에서 비교한 최대 오차는 {ray_error:.8f}m입니다. 손계산 가능한 두 배치와 도착 상태·최종 명령·위치 정렬·목표 메타데이터를 손상시킨 네 사례로 검사기의 오판 여부도 확인했습니다. 개발 1회와 최종 비교 6회는 분리하고 소스 해시를 동결했습니다. 반복 번호는 무작위 차량 특성을 바꾼 seed가 아닙니다.</p>
<p><a href="results/final_verification.json">6회 독립 재판정</a> · <a href="results/release_audit.json">최종 감사</a> · <a href="results/verification_negative_controls.json">손계산·손상 검사</a> · <a href="protocol.json">동결 조건</a> · <a href="artifact_manifest.json">자료 SHA256</a> · <a href="environment.json">실제 실행 환경</a></p>
<h2>개별 실행 수치</h2><div class="scroll"><table><thead><tr><th>실행</th><th>결과</th><th>경과 [s]</th><th>목적지 거리 [m]</th><th>이동 [m]</th><th>최소 간격 [m]</th><th>Nav2 코드</th></tr></thead><tbody>{per_trial}</tbody></table></div>
{details}
<h2>재실행과 출처</h2><p>D드라이브 원본: <code>D:\\IsaacSim\\projects\\isaac_go2_deepc\\navigation_photo_v3</code>.<br>새 GUI 실행은 <code>D:\\IsaacSim\\launchers\\25_Start_Go2_Photo_Room.vbs</code> 등을 사용하십시오. 보조 콘솔 없이 Isaac Sim 창에서 자동 주행하며 기존 결과는 덮어쓰지 않습니다.</p>
<p><a href="README_ko.txt">실행·자료 안내</a> · <a href="sources.json">근거 목록</a> · <a href="https://docs.isaacsim.omniverse.nvidia.com/latest/robot_simulation/ext_isaacsim_robot_policy_example.html">NVIDIA 제공 로봇 정책</a> · <a href="https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/navigation_plugins/setup_navigation_plugins/">Nav2 계획기·형상 설정</a> · <a href="https://openusd.org/dev/api/class_usd_geom_gprim.html">USD 표시 속성</a></p>
</main></html>'''
(HERE/'report.html').write_text(body,encoding='utf-8')
print('REPORT_WRITTEN',counts)
