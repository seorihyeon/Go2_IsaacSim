"""Static scientific figures and linked evidence from completed native trials."""
from pathlib import Path
from collections import Counter
import csv
import json
import html
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image
from layout import SCENARIOS,GAPS

HERE=Path(__file__).resolve().parent
FIG=HERE/'figures';FIG.mkdir(exist_ok=True)
metrics=json.loads((HERE/'results/final_verification.json').read_text(encoding='utf-8'))
assert len(metrics)==12
names={'wide120':'중앙 통로1.2m','medium100':'중앙 통로1.0m','tight080':'중앙 통로0.8m',
       'detour070':'중앙0.7m＋옆길','blocked060':'중앙0.6m·옆길 없음','slalom':'책상·의자 연속 우회'}
outcomes={'arrived':'도착','no_route_stopped':'경로 없음·정지','planner_timeout':'계획 시간 초과',
          'navigation_aborted':'내비게이션 중단','proxy_overlap':'대체 형상 겹침','fallen':'전도',
          'goal_rejected':'목표 거절','not_arrived':'미도착'}
plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':10})
fig,axes=plt.subplots(3,2,figsize=(16,13),layout='constrained')
for ax,scenario in zip(axes.flat,SCENARIOS):
    scene=json.loads((HERE/'results'/f'final1_{scenario}'/'scene_geometry.json').read_text())
    for b in scene['components']:
        x,y,z=b['center'];sx,sy,sz=b['size']
        if b['family']=='wall':continue
        projected=z-sz/2<.65 and z+sz/2>.05
        ax.add_patch(Rectangle((x-sx/2,y-sy/2),sx,sy,
                              facecolor='#679bb8' if b['family'] in ['seat','back'] else '#a57c50',
                              alpha=.65 if projected else .12,edgecolor='#636c74',lw=.5))
    for repeat,color in [(1,'#c33d3b'),(2,'#6f56a1')]:
        folder=HERE/'results'/f'final{repeat}_{scenario}'
        with (folder/'trace.csv').open() as f:rows=list(csv.DictReader(f))
        ax.plot([float(r['x']) for r in rows],[float(r['y']) for r in rows],color=color,lw=1.8,label=f'{repeat}회 실제 궤적')
        metric=next(m for m in metrics if m['directory']==f'final{repeat}_{scenario}')
        if metric['verdict'] not in ['arrived','no_route_stopped']:
            ax.scatter(float(rows[-1]['x']),float(rows[-1]['y']),marker='X',s=65,color=color,zorder=8,label='주행 중단 위치')
    ax.scatter(0,0,c='#344d59',s=40,label='시작',zorder=5)
    ax.scatter(10,0,c='#228654',marker='*',s=90,label='목표',zorder=5)
    ax.set(xlim=(-.8,12.8),ylim=(-2.9,2.9),aspect='equal',title=names[scenario],xlabel='x [m]',ylabel='y [m]')
    ax.grid(alpha=.2);ax.legend(loc='lower left',fontsize=8,ncol=2)
fig.savefig(FIG/'trajectories.png',dpi=160);fig.savefig(FIG/'trajectories.svg');plt.close(fig)

probe=json.loads((HERE/'results/probe0/sensor_audit.json').read_text())
fig,ax=plt.subplots(figsize=(8,3.7),layout='constrained')
for j,case in enumerate(probe['cases']):
    ax.bar([i+j*.3 for i in range(4)],[case['multi_hits'].get('/World/ProbeLeg'+str(i),0) for i in range(4)],
           width=.27,label=f"다중 높이·위상{case['phase_deg']:.2f}°")
ax.set(xticks=[i+.15 for i in range(4)],xticklabels=['다리1','다리2','다리3','다리4'],
       ylabel='관측한 물리 광선 수',title='약2m 앞4cm 다리: 기존60cm 높이 스캔은 두 위상 모두0개')
ax.set_ylim(0,8.5);ax.legend();ax.grid(axis='y',alpha=.2);fig.savefig(FIG/'sensor_probe.png',dpi=160);plt.close(fig)

table='';sections=''
for scenario in SCENARIOS:
    group=[m for m in metrics if m['scenario']==scenario]
    counts=Counter(m['verdict'] for m in group)
    label=' / '.join(f'{outcomes[k]} {v}회' for k,v in counts.items())
    arrived=[m for m in group if m['verdict']=='arrived']
    time=f"{min(m['elapsed_from_goal_s'] for m in arrived):.1f}–{max(m['elapsed_from_goal_s'] for m in arrived):.1f}s" if arrived else '—'
    error=f"{min(m['position_error_m'] for m in arrived):.3f}–{max(m['position_error_m'] for m in arrived):.3f}m" if arrived else '—'
    table+=f"<tr><th>{names[scenario]}</th><td>{label}</td><td>{time}</td><td>{error}</td><td>{min(m['min_proxy_euclidean_gap_m'] for m in group):.3f}m</td><td>{sum(m['footprint_overlap_physics_samples'] for m in group)}</td></tr>"
    folder=f'final1_{scenario}'
    sections+=f'''<section><h2>{names[scenario]}</h2><p>{label}</p>
    <img loading="lazy" src="results/{folder}/scene.png" alt="실제 Isaac Sim 가구 장면">
    <details><summary>실제 주행 애니메이션 보기</summary><img loading="lazy" src="results/{folder}/navigation.gif" alt="Go2 물리 주행 렌더링"></details>
    <p><a href="results/{folder}/trace.csv">10Hz 관측·명령</a> · <a href="results/{folder}/physics_trace.csv">200Hz 물리 궤적</a> ·
    <a href="results/{folder}/leg_visibility.json">다리별 관측·가림</a> · <a href="results/{folder}/sensor_audit.json">광선 교차검증</a> ·
    <a href="results/{folder}/scene_geometry.json">가구 부품·치수</a> · <a href="results/{folder}/result.json">실행기 원시 결과</a></p></section>'''
slalom=[m for m in metrics if m['scenario']=='slalom']
def coordinate(v):return '미통과' if v is None else f'{v:+.2f}m'
slalom_text=' / '.join(f"{i+1}회 {outcomes[m['verdict']]}: x3m의 y={coordinate(m['slalom_cross_y_m'][0])}, x6m의 y={coordinate(m['slalom_cross_y_m'][1])}" for i,m in enumerate(slalom))
arrived_count=sum(m['verdict']=='arrived' for m in metrics)
safe_stopped=sum(m['verdict']=='no_route_stopped' for m in metrics)
overlaps=sum(m['footprint_overlap_physics_samples'] for m in metrics)
falls=sum(m['fallen_physics_samples'] for m in metrics)
failures=sum(m['verdict'] not in ['arrived','no_route_stopped'] for m in metrics)
failure_section=''
diagnosis=HERE/'results/medium100_failure_diagnosis.json'
if diagnosis.exists():
    detail=json.loads(diagnosis.read_text(encoding='utf-8'))
    failure_section=f'''<h2>1.0m 통로는 아직 안정적으로 통과하지 못함</h2>
    <p>첫 실행은 도착했으나 두 번째 실행은 x약4.43m에서 중단됐습니다. 실제 로그는 RPP 충돌 예측 경고 후 Smac의 Start occupied(205)입니다.
    독립 기하 검사에서 대체 형상 겹침은 없었고, 패딩까지 포함한1.16×0.8m 형상의 최소 연속 기하 간격도 약{detail['min_exact_geometry_padded_gap_near_gate_m']*100:.2f}cm 남았습니다.
    이 여유는5cm 격자보다 작습니다. 현재 위치의 costmap 점유 판정과 연속 기하 간격이 달랐다는 사실까지 확인했으며,
    costmap cell 스냅샷을 저장하지 않아 격자화·방향 이산화·추종 편차의 기여를 분리하지는 못했습니다.
    이는 현재 고정 구성의 좁은 통로 처리 한계이며, 실물 Go2나 Nav2 전체의 불가능성을 뜻하지 않습니다.</p>
    <img src="results/final2_medium100/scene.png" alt="1m 두 번째 실행에서 가구 앞에 정지한 실제 장면">
    <p><a href="results/medium100_failure_diagnosis.json">기하 대조와 해석 한계</a> ·
    <a href="work/final2_medium100_nav2.log">실제 Nav2 로그</a> ·
    <a href="results/final2_medium100/physics_trace.csv">실패 실행의 물리 궤적</a></p>'''
body=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Go2 · 의자와 책상 사이 통과 시험</title><style>
body{{margin:0;background:#f3f5f6;color:#25323d;font:16px/1.8 "Malgun Gothic",sans-serif}}main{{max-width:1150px;margin:auto;background:white;padding:36px}}h1{{font-size:31px}}h2{{font-size:22px;margin-top:36px}}.result{{background:#fff4df;border-left:5px solid #b77b26;padding:16px 22px}}.meta{{color:#64717b;font-size:14px}}table{{width:100%;border-collapse:collapse;font-size:14px}}th,td{{text-align:left;border-bottom:1px solid #d9dfe4;padding:11px 7px}}thead{{background:#eef2f5}}img{{max-width:100%;height:auto}}a,summary{{color:#246a9b}}summary{{cursor:pointer;padding:10px 0}}section{{border-top:1px solid #e2e7ea;margin-top:32px}}code{{font-size:14px;overflow-wrap:anywhere}}</style><main>
<p class="meta">2026-12-10 · Isaac Sim 6.2.0 · Go2 제공 RL 정책 · Nav2 Jazzy 1.3.14</p>
<h1>의자·책상이 많을 때 그 사이로 이동할 수 있는가?</h1>
<div class="result">6개 배치×2회, 총12회 고정 설정 시험: 도착 {arrived_count}회, 실제 경로 없음 판정 후 정지 {safe_stopped}회, 주행 중단 등 {failures}회.
200Hz 원시 기록의 대체 형상 겹침 표본 {overlaps}개, 전도 기준 초과 표본 {falls}개. 결과가 다른 조건은 아래 표에서 구분했습니다.</div>
<p>의자6개와 책상2개를 좌판·등받이·4cm 다리·상판·하부 패널로 나눠 물리 collider를 만들었습니다.
절차적으로 만든 연습용 치수이며 특정 제품의 측정 모델은 아닙니다. 통로 폭 시험과 실제 연속 우회 시험을 분리했습니다.</p>
<h2>고정 설정 반복 결과</h2><table><thead><tr><th>배치</th><th>2회 결과</th><th>도착 확인 시간</th><th>최종 오차</th><th>최소 대체 형상 간격</th><th>겹침 표본</th></tr></thead><tbody>{table}</tbody></table>
<p class="meta">시간은 목표 전송 후1초 연속 도착 확인까지의 시뮬레이션 시간이며, 수치는 두 실행의 최소–최대 범위입니다.
통로 폭은 중앙 gate의 가구 좌판 사이 치수입니다. 전체 환경의 최솟값이나 실물 Go2의 통과 한계를 의미하지 않습니다.
최소 간격은 벽과 가구 전체를 대상으로 합니다. 0.8m는 설정한 대체 형상 폭0.64m＋좌우 padding0.08m씩의 경계입니다. 실제 발별 충돌·접촉 힘은 측정하지 않았습니다.</p>
<img src="figures/trajectories.png" alt="여섯 배치의 실제 궤적 두 반복 비교"><p><a href="figures/trajectories.svg">궤적 SVG</a></p>
{failure_section}<h2>센서가 작은 다리를 인식하는지 먼저 확인</h2>
<p>약2m 앞의4cm 다리4개를 따로 설치했습니다. 기존 높이0.6m 수평 스캔은 모두 놓쳤지만,
높이0.12·0.32·0.46·0.62m의 실제 PhysX 광선은 빔 위상0°와0.25° 모두 네 다리를 관측했습니다.
광선 교차 거리는 별도 ray–box 계산과 수치 오차 범위에서 일치했습니다. 이는 구현의 일치 검사이며 실물 센서 정확도를 뜻하지 않습니다.</p>
<img src="figures/sensor_probe.png" alt="작은 다리 관측 시험"><p><a href="results/probe0/sensor_audit.json">센서 probe 원시 결과</a></p>
<p>721개 방향(0.5° 간격)×4높이의 광선에서 자기 로봇 collider를 제외하고 가장 가까운 물체를 선택합니다.
방향마다 네 높이 거리의 최솟값을 한 개의 가상2D LaserScan으로 투영했습니다. 여러 높이의 관측을 독립적으로 clearing해서 서로 지우는 문제를 피하기 위한 구성입니다.
가구 정보는 지도나 제어기에 직접 전달하지 않습니다. 지도에는 외곽 벽만 있으며, 가구는 실제 광선 관측으로 들어옵니다.</p>
<p>0.5° 간격은5m에서 약4.36cm이므로 얇은 다리가 광선 사이에 들어갈 수 있습니다. 교차 계산 정확도가 모든 물체의 관측을 뜻하지 않습니다.
주행별 다리 관측 파일에 hit 수·최초 관측 시각·관측 거리·가장 가까운 위치에서의 가림 여부를 따로 기록했습니다.</p>
<h2>연속 우회 조건</h2><p>책상 하부 패널과 의자가 번갈아 경로를 막아 x3m에서는 아래쪽, x6m에서는 위쪽으로 가야 합니다.
목표는 (10,0)m이며 도착 방향은 제한하지 않았습니다. {html.escape(slalom_text)}</p>
<h2>제어·검증 조건</h2><ul><li>Smac Hybrid-A*로 로봇 방향과 전체 평면 형상을 고려한 경로를 계획하고, RPP로10Hz 속도 명령을 만듭니다. 격자5cm, 최소 계획 회전 반경0.45m, 전진 명령 상한0.30m/s, 회전 명령 상한0.70rad/s입니다.</li>
<li>보수적1.0×0.64m 평면 대체 형상을 높이0.05–0.65m의 가구 부품에 대조했습니다. 물리200Hz 기록을 다른 polygon-clipping 구현으로 검사했고10Hz 도착 관측과 같은 실제 위치인지 연결 검사했습니다.</li>
<li>도착은 Nav2 성공·실제 거리0.35m 이내가11개 연속 표본(1초)이고, 명령0·최근1초 실제 위치 변화5cm 미만이어야 합니다. 실행기 자체의 성공 표시는 별도 원시 검사 없이 성공으로 인정하지 않습니다.</li>
<li>경로 없음208·계획 시간 초과207·설정 오류·추종 실패를 분리했습니다. 막힌 조건의 정지를 도착 성공으로 세지 않습니다.</li></ul>
<h2>실행과 자료</h2><p>프로젝트: <code>D:\\IsaacSim\\projects\\isaac_go2_deepc\\navigation_office_v2</code><br>
GUI 실행: <code>D:\\IsaacSim\\launchers\\22_Start_Go2_Office.vbs</code> · 보고서 실행: <code>23_Open_Go2_Office_Report.vbs</code></p>
<p><a href="README_ko.txt">실행·인수인계</a> · <a href="protocol.json">동결 조건·제어 소스 해시</a> · <a href="environment.json">실제 환경·이미지 ID</a> ·
<a href="results/final_verification.json">12회 독립 검증 결과</a> · <a href="results/verification_negative_controls.json">손상 기록 검출 검사</a> · <a href="results/gui_launcher_verification.json">실제 GUI 실행기 검사</a> · <a href="sources.json">기술 출처</a></p>
<h2>실물 적용과 구분할 범위</h2><p>평지·고정 가구·정확한 시뮬레이션 위치를 사용했습니다. 센서는 자기 몸체를 제외하는 이상적 다중 평면 관측이며 실제 장착 위치의 가림·노이즈·지연을 재현하지 않았습니다.
네 높이 사이의 모든 낮은 가로대를 보장해서 볼 수 있는 것도 아닙니다. 물리는 계산 중 일시 정지하므로 실시간 응답 성능으로 해석하지 않습니다.
제공 보행 정책은 실물 SPORT 펌웨어와 다릅니다. 실제 기체에 명령을 보내지 않았으며 DeePC는 사용하지 않았습니다.</p>
{sections}</main></html>'''
(HERE/'report.html').write_text(body,encoding='utf-8')
print('REPORT_WRITTEN',HERE/'report.html')
