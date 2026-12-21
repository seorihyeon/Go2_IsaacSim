"""Scientific plots and a self-contained local index of the native experiment."""
from pathlib import Path
import csv
import html
import json
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image
from analyze import analyze

HERE=Path(__file__).resolve().parent
FIGURES=HERE/'figures'
FIGURES.mkdir(exist_ok=True)
SCENARIOS=['static','appearing','blocked']
LABELS={'static':'정적 장애물','appearing':'주행 중 장애물 출현','blocked':'통로 완전 차단'}
plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':11})
metrics=[]
traces={}
paths={}
for scenario in SCENARIOS:
    folder=HERE/'results'/f'acceptance1_{scenario}'
    metrics.append(analyze(folder))
    with (folder/'trace.csv').open(encoding='utf-8') as f:
        traces[scenario]=[{k:(v if k=='state' else float(v) if v not in ['None',''] else None)
                           for k,v in r.items()} for r in csv.DictReader(f)]
    paths[scenario]=json.loads((folder.parent/(folder.name+'_paths.json')).read_text(encoding='utf-8'))

fig,axes=plt.subplots(3,1,figsize=(12,12),layout='constrained')
for ax,scenario in zip(axes,SCENARIOS):
    rows=traces[scenario]
    ax.set(xlim=(-.8,12.8),ylim=(-2.9,2.9),xlabel='x [m]',ylabel='y [m]',title=LABELS[scenario],aspect='equal')
    ax.set_facecolor('#f4f6f8')
    rect=(5.,-2.9,1.,5.8) if scenario=='blocked' else (4.75,-1.1,1.5,2.2)
    ax.add_patch(Rectangle(rect[:2],rect[2],rect[3],color='#e49c69',alpha=.8,label='물리 장애물'))
    if paths[scenario]:
        p=next((p for p in paths[scenario] if any(4.75<=x<=6.25 and abs(y)>1.42 for x,y in p['points'])),paths[scenario][0])
        ax.plot(*zip(*p['points']),color='#418cc2',ls='--',lw=1.8,label='Nav2 계획 경로 예시')
    if scenario=='appearing':
        p=paths[scenario][0]
        ax.plot(*zip(*p['points']),color='#8593a0',ls=':',lw=1.6,label='출현 전 계획')
        event=next(r for r in rows if r['obstacle_active'])
        ax.scatter(event['x'],event['y'],marker='D',s=45,color='#964ac4',zorder=5,label='장애물 출현 시 실제 위치')
    ax.plot([r['x'] for r in rows],[r['y'] for r in rows],color='#c84142',lw=2,label='실제 Go2 궤적')
    ax.scatter(0,0,s=65,color='#304554',marker='o',label='시작',zorder=4)
    ax.scatter(10,0,s=110,color='#268557',marker='*',label='목표',zorder=4)
    ax.grid(alpha=.2)
    ax.legend(loc='lower left',ncol=3,fontsize=9)
fig.savefig(FIGURES/'trajectories.png',dpi=160)
fig.savefig(FIGURES/'trajectories.svg')
plt.close(fig)

fig,axes=plt.subplots(3,1,figsize=(11,9),layout='constrained')
for scenario,color in zip(SCENARIOS,['#346d9c','#bd5c32','#3b8064']):
    rows=traces[scenario]
    times=[r['t']-3 for r in rows]
    axes[0].plot(times,[r['goal_distance'] for r in rows],label=LABELS[scenario],color=color)
    axes[1].plot(times,[r['vx'] for r in rows],color=color,label=LABELS[scenario])
    axes[2].plot(times,[r['clearance'] for r in rows],color=color,label=LABELS[scenario])
axes[0].axhline(.35,color='gray',ls='--',lw=1)
axes[1].axhline(.45,color='gray',ls='--',lw=1,label='명령 상한 .45m/s (측정 속도 상한 아님)')
axes[2].axhline(0,color='black',ls='--',lw=1)
for ax,y in zip(axes,['목표 거리 [m]','측정 전진 속도 [m/s]','보수적 footprint의 축 분리 간격 [m]']):
    ax.set(xlabel='목표 전송 이후 시뮬레이션 시간 [s]',ylabel=y)
    ax.grid(alpha=.2);ax.legend(fontsize=9)
fig.savefig(FIGURES/'measurements.png',dpi=150)
plt.close(fig)

# Representative native rendered frames, including before and after appearance.
gif=Image.open(HERE/'results'/'acceptance1_appearing'/'navigation.gif')
for second in [5,10,15,20]:
    gif.seek(min(second,gif.n_frames-1))
    gif.convert('RGB').save(FIGURES/f'appearing_frame_{second:02d}.png')

table=''
for m in metrics:
    arrived=m['scenario']!='blocked'
    table+=f'''<tr><th>{LABELS[m['scenario']]}</th><td>{'우회·도착' if arrived else '경로 없음·정지'}</td>
    <td>{f"{m['elapsed_from_goal_s']:.1f} s" if arrived else '미도착 (정상 차단)'}</td>
    <td>{f"{m['position_error_m']:.3f} m" if arrived else '—'}</td>
    <td>{m['min_euclidean_footprint_gap_m']:.3f} m</td><td>{m['footprint_overlap_samples']}</td></tr>'''
appearing=metrics[1]
blocked=metrics[2]
sections=''
for scenario in SCENARIOS:
    m=next(m for m in metrics if m['scenario']==scenario)
    sections+=f'''<section id="{scenario}"><h2>{LABELS[scenario]}</h2>
    <img src="results/acceptance1_{scenario}/scene.png" alt="{LABELS[scenario]} 실제 Isaac Sim 최종 장면">
    <details><summary>실제 주행 애니메이션 보기 · 1초 간격 렌더링</summary>
    <img loading="lazy" src="results/acceptance1_{scenario}/navigation.gif" alt="실제 물리 시뮬레이션 주행"></details>
    <p><a href="results/acceptance1_{scenario}/trace.csv">원시 궤적·명령 CSV</a> ·
    <a href="results/acceptance1_{scenario}/result.json">실행 결과</a> ·
    <a href="results/acceptance1_{scenario}_paths.json">Nav2 계획 경로</a> ·
    <a href="results/acceptance1_{scenario}/scans.jsonl">물리 raycast 스캔</a> ·
    <a href="results/acceptance1_{scenario}/scene_snapshot.usda">USD 장면 스냅샷</a></p></section>'''

report=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Go2 · Isaac Sim 장애물 회피 내비게이션</title>
<style>body{{font:17px/1.75 "Malgun Gothic",sans-serif;color:#26313b;background:#f6f7f8;margin:0}}main{{max-width:1100px;margin:auto;padding:42px 32px;background:white}}h1{{font-size:32px;line-height:1.4}}h2{{margin-top:42px;font-size:23px}}h3{{font-size:18px}}p{{max-width:1000px}}.meta{{color:#596875}}.result{{border-left:5px solid #268557;background:#eef6f1;padding:16px 22px}}table{{border-collapse:collapse;width:100%;font-size:15px}}th,td{{text-align:left;border-bottom:1px solid #d9dfe4;padding:12px 9px}}thead{{background:#edf2f5}}img{{max-width:100%;height:auto;border:1px solid #e5e8eb}}a{{color:#246da0}}code{{font-size:14px;overflow-wrap:anywhere}}summary{{cursor:pointer;color:#246da0;padding:10px 0}}.small{{font-size:14px;color:#586570}}section{{border-top:1px solid #e5e8eb;margin-top:30px}}li{{margin:7px 0}}</style>
<main><p class="meta">2026-12-10 · 기능 통합 검증 · Isaac Sim 6.2.0 / ROS2 Jazzy / Nav2 1.3.14</p>
<h1>Go2가 장애물을 피해<br>지정 지점까지 이동하도록 구현</h1>
<div class="result">정적 장애물과 주행 중 나타난 장애물을 우회해 목표 (10, 0)m에 도착했습니다.
통로 완전 차단에서는 실제 경로 계획 실패 코드 208을 받고 정지했습니다.
세 최종 실행의 10Hz 기록에서 보수적 footprint 겹침과 전도 판정은 모두 0회입니다.</div>
<p>Navfn 전역 경로 계획(A*, 2Hz) → Regulated Pure Pursuit 경로 추종(10Hz) → 제공 Go2 RL 보행 정책 → 실제 관절·접촉 물리(200Hz)로 연결했습니다.
목표는 위치 도달이며 최종 방향은 제한하지 않습니다. 장애물 위치를 주행 제어기에 직접 전달하거나 로봇 위치를 경로에 맞춰 이동시키지 않았습니다. DeePC는 이 단계에 사용하지 않았습니다.</p>
<h2>최종 고정 설정 결과</h2><table><thead><tr><th>조건</th><th>결과</th><th>목표 전송→확인</th><th>최종 위치 오차</th><th>최소 형상 간격*</th><th>겹침 표본</th></tr></thead><tbody>{table}</tbody></table>
<p class="small">*1.0×0.64m 평면 직사각형과 벽·물리 장애물 사이 유클리드 최소 거리. 독립 polygon clipping과 선분 거리로 재계산했습니다.
공통 최소값은 시작점 뒤쪽 벽에서 발생합니다. 접촉 힘 센서를 측정한 결과가 아니며 10Hz 표본 사이의 접촉 부재를 보장하지 않습니다.
시간은 1초 연속 도착 확인까지 포함한 시뮬레이션 시간입니다. 조건별 고정 설정 최종 1회이며 통계적 성공률을 뜻하지 않습니다.</p>
<img src="figures/trajectories.png" alt="세 조건 실제 궤적과 계획 경로 비교"><p><a href="figures/trajectories.svg">궤적 SVG</a></p>
<h2>주행 중 장애물 출현에 대한 근거</h2>
<p>처음에는 중앙 장애물이 없는 직선 경로입니다. 실제 측정 x가 2m를 넘으면 물리 상자를 앞쪽에 출현시켰습니다.
출현 시각 {appearing['obstacle_appeared_s']:.1f}s, 첫 우회 계획 {appearing['first_detour_plan_s']:.1f}s로,
기록된 스캔→우회 계획 차이는 {appearing['scan_to_detour_sim_seconds']:.1f}s입니다.
정면 광선 거리는 {appearing['forward_scan_before_m']:.2f}→{appearing['forward_scan_after_m']:.2f}m로 변했습니다.
실제 로봇 궤적도 상자 옆을 통과했으며, 상자 x범위에서 중심의 최소 옆 이동은 {appearing['min_lateral_offset_beside_box_m']:.2f}m였습니다.
이 시간차는 10Hz 기록의 분해능과 물리 일시정지 방식에 영향을 받으므로 실시간 반응속도로 해석하지 않습니다.</p>
<h2>완전 차단은 이동 실패와 구분</h2>
<p>폭 5.8m의 막힌 벽에는 우회 경로가 없습니다. Nav2가 NO_VALID_PATH=208로 목표를 중단했고,
종료 전 1초의 명령은 모두 0, 실제 위치 변화는 {blocked['last_second_displacement_m']*1000:.1f}mm였습니다.
이는 제자리 보행·몸통 흔들림을 포함한 측정값입니다. 단순 목표 거절이나 설정 오류를 안전 정지 성공으로 세지 않았습니다.</p>
<img src="figures/measurements.png" alt="목표 거리 측정 속도 형상 간격의 시간 기록">
<h2>실행 방법</h2><ol>
<li><code>D:\\IsaacSim\\launchers\\18_Start_Go2_Navigation.vbs</code>: 주행 중 장애물 출현 데모. 터미널 없이 Isaac Sim GUI를 엽니다.</li>
<li><code>19_Start_Go2_Static_Obstacle.vbs</code>: 정적 장애물 우회. <code>20_Start_Go2_Blocked_Passage.vbs</code>: 완전 차단 정지.</li>
<li><code>21_Open_Go2_Navigation_Report.vbs</code>: 이 보고서. 각 데모는 새 결과 폴더를 만들고 종료합니다. 실제 VBS 실행기로 출현 조건을 추가 확인했고, 목표 전송 후26.3초·최종 오차.221m로 독립 검사도 통과했습니다. <a href="results/gui_launcher_verification.json">실행기 주행 검사</a></li></ol>
<p>Docker Desktop과 검증된 이미지 <code>isaac-go2-navigation:v1</code>가 필요합니다. 첫 실행에는 엔진·정책 로딩 시간이 걸립니다.
통신은 이 PC의 TCP 8877 및 격리된 ROS 도메인73을 사용합니다. 기존 컨테이너를 종료하지 않습니다.</p>
<h2>확인한 범위와 실제 기체까지 남은 차이</h2><ul>
<li>평지 실내 연습 환경입니다. 정확한 시뮬레이션 위치·방향을 쓰며 SLAM/AMCL은 사용하지 않았습니다.</li>
<li>수평 PhysX raycast 361개, 12m, 10Hz의 이상적 평면 스캔입니다. 실제 Go2 LiDAR·카메라의 노이즈와 지연을 재현하지 않았습니다.</li>
<li>주행 중 출현한 뒤 고정된 상자를 검증했습니다. 계속 움직이는 사람·동적 장애물 추적 실험은 아닙니다.</li>
<li>제공 RL 정책은 실제 Go2의 SPORT 펌웨어와 다릅니다. 실물 접속·명령 전송은 하지 않았습니다.</li>
<li>물리는 내비게이션 응답 계산 중 정지합니다. 실시간 마감 시간, 거친 지형, 실물 배포, DeePC 성능의 검증으로 해석하지 않습니다.</li>
</ul>
<h2>재현·검증 자료</h2><p><a href="README_ko.txt">실행 및 인수인계</a> · <a href="protocol.json">고정 실험 규약·소스 해시</a> ·
<a href="results/acceptance1_verification.json">독립 원시 데이터 검사</a> · <a href="results/verification_negative_controls.json">잘못된 결과 5종의 검출 검사</a> ·
<a href="environment.json">실행 환경</a> · <a href="sources.json">출처 및 실제 API 확인</a></p>
<p>도착은 실제 거리 ≤0.35m와 Nav2 성공 상태가 연속 1초 유지되는지 확인했습니다. 조향·속도 명령 제한, 적용 명령의 시간 정렬,
원시 스캔과 궤적의 표본 대응, 기울기·높이, 원시 경로의 변경을 별도 검사했습니다.
개발 단계의 BT 포트 불일치로 발생한 목표 거절은 <code>results/development_clear</code>에 실패로 보존했습니다.
설치된 Nav2 헤더가 지원하는 포트로 수정했습니다. 또한 <a href="results/validation_static/result.json">초기 고정 설정 재시험</a>에서는 우회 후 최종 방향을 맞추는 과정에서 진행 실패105가 발생했습니다. 사용자 요청에 없는 최종 방향 제한만 해제하고 위치 허용값은 유지했으며, 독립 설계 재검토 후 acceptance1 세 조건을 다시 검증했습니다. 실패 원시 자료와 이전 설정도 보존했습니다.</p>
<h2>기술 출처</h2><ul>
<li><a href="https://docs.isaacsim.omniverse.nvidia.com/latest/robot_simulation/ext_isaacsim_robot_policy_example.html">NVIDIA · RL 정책 예제</a>와 설치본 <code>RobotPolicyRunner / get_go2_spec</code> 문서·실행 예제.</li>
<li><a href="https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/planners_plugins/configuring_navfn/">Nav2 Jazzy · Navfn</a>와
<a href="https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/">Regulated Pure Pursuit</a>.</li>
<li><a href="https://docs.nav2.org/jazzy/configuration_and_development/tuning_guide/">Nav2 튜닝 가이드</a>: 본 실험의 우회는 전역 경로 재계획이 담당하며 RPP 자체가 주변을 탐색하는 국소 회피기는 아닙니다.</li></ul>
{sections}<p class="meta">프로젝트 원본: <code>D:\\IsaacSim\\projects\\isaac_go2_deepc\\navigation_v1</code><br>
최종 데이터: <code>results/acceptance1_*</code> · 개발 기록과 최종 기록을 분리해 보존합니다.</p></main></html>'''
(HERE/'report.html').write_text(report,encoding='utf-8')
print('REPORT_WRITTEN',HERE/'report.html')
