"""Observed geometry and navigation evidence; physical line tests remain separate."""
from pathlib import Path
from collections import Counter
import csv,json,html,runpy
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from layout import SCENARIOS,build_layout,BOUNDS
from footprint import profiles

HERE=Path(__file__).resolve().parent;FIG=HERE/'figures';FIG.mkdir(exist_ok=True)
metrics=json.loads((HERE/'results/final_verification.json').read_text(encoding='utf-8'));assert len(metrics)==16
physical=json.loads((HERE/'results/physical_verification.json').read_text(encoding='utf-8'));assert len(physical)==2
dynamic=json.loads((HERE/'results/dynamic_verification.json').read_text(encoding='utf-8'));assert len(dynamic)==2
calibration=json.loads((HERE/'results/calibration/summary.json').read_text(encoding='utf-8'))
config=profiles()
runpy.run_path(str(HERE/'plot_robot_envelope.py'),run_name='__main__')
names={'baseline':'기본 배치','pulled_chairs':'의자 두 개 인출','blocked_main':'주통로 차단'}
labels={'legacy':'기존 형상＋8cm 패딩','measured':'측정 형상＋3cm 패딩'}
outcomes={'arrived':'도착','no_route_stopped':'계획기 경로 없음·정지','navigation_aborted':'내비게이션 중단',
          'envelope_violation':'보행 형상 범위 초과','proxy_overlap':'보수적 형상 겹침','fallen':'전도',
          'planner_timeout':'계획 시간 초과','not_arrived':'미도착','goal_rejected':'목표 거절'}
colors={'legacy':['#bc4f35','#d39c43'],'measured':['#246b9a','#23a38a']}
plt.rcParams.update({'font.family':'Malgun Gothic','axes.unicode_minus':False,'font.size':10})
fig,ax=plt.subplots(figsize=(9,8),layout='constrained')
for profile in ['legacy','measured']:
    xmin,xmax,ymin,ymax=config[profile]['bounds'];pad=config[profile]['padding_m'];color=colors[profile][0]
    ax.add_patch(Rectangle((xmin,ymin),xmax-xmin,ymax-ymin,fc=color,alpha=.12,ec=color,lw=2,label=labels[profile]+' · 원형상'))
    ax.add_patch(Rectangle((xmin-pad,ymin-pad),xmax-xmin+2*pad,ymax-ymin+2*pad,fill=False,ec=color,lw=2,ls='--',label=labels[profile]+' · 패딩 포함'))
ax.add_patch(Rectangle((-.35,-.155),.7,.31,fill=False,ec='#65696c',ls=':',lw=2,label='공식 정지 치수 참고 · 중심 위치는 도식용'))
ax.scatter(0,0,marker='+',s=75,c='#273337',label='명령·위치 기준점');ax.axhline(0,color='#ccc',lw=.7);ax.axvline(0,color='#ccc',lw=.7)
ax.set(xlim=(-.68,.68),ylim=(-.53,.53),aspect='equal',xlabel='전후 x [m]',ylabel='좌우 y [m]',title='계획 형상 비교 · 실제 로봇의 크기·충돌체는 변경하지 않음')
ax.legend(loc='upper right',fontsize=8);ax.grid(alpha=.15);fig.savefig(FIG/'footprints.png',dpi=170);plt.close(fig)

with (HERE/'results/calibration/bounds_schema_reconstructed.csv').open() as f:rows=list(csv.DictReader(f))
rows=[r for r in rows if r['phase']!='settle']
fig,axes=plt.subplots(2,1,figsize=(12,6),layout='constrained')
time=[float(r['t']) for r in rows]
axes[0].plot(time,[float(r['xmax'])-float(r['xmin']) for r in rows],color='#286b92',lw=1,label='순간 충돌체 전후 범위')
axes[1].plot(time,[float(r['ymax'])-float(r['ymin']) for r in rows],color='#319b7c',lw=1,label='순간 충돌체 좌우 범위')
for ax in axes:ax.grid(alpha=.2);ax.legend(loc='upper right');ax.set_ylabel('범위 [m]')
axes[-1].set_xlabel('자유 공간 측정 시간 [s]');axes[0].set_title('200Hz 충돌체 측정 · 정지/전진/좌우 회전/곡선/후진/정지')
fig.savefig(FIG/'calibration.png',dpi=150);plt.close(fig)

def scene_on(ax,scenario,zoom=False):
    for b in build_layout(scenario):
        x,y,z=b['center'];sx,sy,sz=b['size']
        color='#c87553' if b['family']=='blocker' else '#9baea5' if b['family'] in ['seat','back'] else '#b7b6ad'
        ax.add_patch(Rectangle((x-sx/2,y-sy/2),sx,sy,fc=color,ec='#7d8580',alpha=.7,lw=.4))
    ax.set(xlim=(1.1,5.7) if zoom else (BOUNDS[0]-.2,BOUNDS[1]+.2),
           ylim=(-.4,1.9) if zoom else (BOUNDS[2]-.2,BOUNDS[3]+.2),aspect='equal',xlabel='x [m]',ylabel='y [m]')
    ax.grid(alpha=.15)

fig,axes=plt.subplots(3,1,figsize=(14,18),layout='constrained')
for ax,scenario in zip(axes,SCENARIOS):
    scene_on(ax,scenario)
    for profile in ['legacy','measured']:
        group=[m for m in metrics if m['scenario']==scenario and m['profile']==profile and m['mission']=='room']
        for i,m in enumerate(group):
            with (HERE/'results'/m['directory']/'trace.csv').open() as f:r=list(csv.DictReader(f))
            color=colors[profile][i];ax.plot([float(p['x']) for p in r],[float(p['y']) for p in r],color=color,lw=1.7,label=f'{labels[profile]} {i+1}회 · {outcomes[m["verdict"]]}')
            ax.scatter(float(r[-1]['x']),float(r[-1]['y']),c=color,marker='o' if m['verdict']=='arrived' else 'X',s=35,zorder=5)
    ax.scatter(0,2.2,c='#384f60',s=35);ax.scatter(11.65,-2.75,c='#24805e',marker='*',s=90)
    ax.set_title(names[scenario]+' · 방 전체 자율 이동');ax.legend(loc='lower left',fontsize=8)
fig.savefig(FIG/'room_trajectories.png',dpi=140);fig.savefig(FIG/'room_trajectories.svg');plt.close(fig)

fig,axes=plt.subplots(3,1,figsize=(12,15),layout='constrained')
for i,ax in enumerate(axes):scene_on(ax,'pulled_chairs',zoom=i>0);ax.axvline(3.65,color='#777',ls=':',lw=1)
for profile in ['legacy','measured']:
    group=[m for m in metrics if m['mission']=='gate_aligned' and m['profile']==profile]
    for i,m in enumerate(group):
        with (HERE/'results'/m['directory']/'trace.csv').open() as f:r=list(csv.DictReader(f))
        axes[0].plot([float(p['x']) for p in r],[float(p['y']) for p in r],color=colors[profile][i],lw=1.7,label=f'{labels[profile]} {i+1}회')
for i,m in enumerate(physical):
    with (HERE/'results'/m['directory']/'trace.csv').open() as f:r=list(csv.DictReader(f))
    axes[1].plot([float(p['x']) for p in r],[float(p['y']) for p in r],color=colors['measured'][i],lw=2,label=f'저속 직선 추종 {i+1}회 · {m["diagnostic_verdict"]}')
for i,m in enumerate(dynamic):
    with (HERE/'results'/m['directory']/'trace.csv').open() as f:r=list(csv.DictReader(f))
    axes[2].plot([float(p['x']) for p in r],[float(p['y']) for p in r],color=colors['measured'][i],lw=2,label=f'순간 전신 형상 {i+1}회 · {m["diagnostic_verdict"]}')
axes[0].set_title('동일 Nav2 · 통로 앞 정렬 시작');axes[1].set_title('저속 직선 추종 · 고정 최대 보행 형상 가드');axes[2].set_title('같은 명령 생성기 · 순간 전신 형상 가드')
for ax in axes:ax.legend(loc='lower right',fontsize=9)
fig.savefig(FIG/'gate_trajectories.png',dpi=160);plt.close(fig)

def n_arrived(group):return sum(m['verdict']=='arrived' for m in group)
def safe_gate(m):return m['direct_gate_passed'] and all(m[k]==0 for k in ['footprint_overlap_physics_samples','fallen_physics_samples','envelope_violation_physics_samples'])
def span(group,key,digits=2):
    vals=[m[key] for m in group]
    return '—' if not vals else f'{min(vals):.{digits}f}–{max(vals):.{digits}f}'
table='';trial_table='';media=''
for scenario in SCENARIOS:
    table+=f'<tr><th>{names[scenario]}</th>'
    for profile in ['legacy','measured']:
        g=[m for m in metrics if m['mission']=='room' and m['scenario']==scenario and m['profile']==profile]
        count=Counter(m['verdict'] for m in g);text=' / '.join(f'{outcomes[k]} {v}회' for k,v in count.items())
        a=[m for m in g if m['verdict']=='arrived']
        table+=f'<td><strong>{n_arrived(g)}/2 도착</strong><br>{text}<br>도착 시간 {span(a,"elapsed_from_goal_s",1)}초</td>'
    table+='</tr>'
for m in metrics:
    trial_table+=f'<tr><td>{m["directory"]}</td><td>{outcomes[m["verdict"]]}</td><td>{"예" if safe_gate(m) else "미확인"}</td><td>{m["elapsed_from_goal_s"]:.1f}</td><td>{m["position_error_m"]:.3f}</td><td>{m["min_proxy_euclidean_gap_m"]:.3f}</td><td>{m["navigation_error_code"] if m["navigation_error_code"] is not None else "—"}</td></tr>'
    folder=m['directory']
    media+=f'<details><summary>{folder} · {outcomes[m["verdict"]]}</summary><img loading="lazy" src="results/{folder}/scene.png" alt="실제 최종 물리 장면"><img loading="lazy" src="results/{folder}/navigation.gif" alt="실제 Go2 주행 렌더링"><p><a href="results/{folder}/trace.csv">10Hz 명령·위치</a> · <a href="results/{folder}/physics_trace.csv">200Hz 물리·형상 범위</a> · <a href="results/{folder}/link_transforms.npz">실제 링크 pose</a> · <a href="results/{folder}/collision_geometry.json">당시 관측기 경계·원본</a> · <a href="work/{folder}_nav2.log">Nav2 원시 로그</a></p></details>'
direct_table=''
for profile in ['legacy','measured']:
    g=[m for m in metrics if m['mission']=='gate_aligned' and m['profile']==profile]
    direct_table+=f'<tr><th>{labels[profile]}</th><td>{n_arrived(g)}/2 도착</td><td>{sum(safe_gate(m) for m in g)}/2 전신 직접 통과 확인</td></tr>'
physical_table=''
for m in physical+dynamic:
    folder=m['directory']
    reasons=' / '.join(m.get('verification_failure_reasons',[])) or '—'
    goal_time=json.loads((HERE/'results'/folder/'result.json').read_text())['goal_time']
    gate_elapsed='—' if m['gate_whole_body_exit_s'] is None else f"{m['gate_whole_body_exit_s']-goal_time:.2f}"
    physical_table+=f'<tr><td>{folder}</td><td>{m["diagnostic_verdict"]}<br>{reasons}<br>실행 상태: {m["declared_status"]}</td><td>{gate_elapsed}</td><td>{m["min_proxy_euclidean_gap_m"]:.3f}m</td><td>{m["footprint_overlap_physics_samples"]}/{m["fallen_physics_samples"]}/{m["envelope_violation_physics_samples"]}</td></tr>'
    media+=f'<details><summary>{folder} · 별도 저속 물리 진단</summary><img loading="lazy" src="results/{folder}/scene.png" alt="직선 물리 진단"><img loading="lazy" src="results/{folder}/navigation.gif" alt="저속 실제 보행"><p><a href="results/{folder}/trace.csv">직선 진단 명령·상태</a> · <a href="results/{folder}/physics_trace.csv">전신 범위 원시 기록</a> · <a href="results/{folder}/result.json">진단 실행 요약</a></p></details>'
old_arr=n_arrived([m for m in metrics if m['profile']=='legacy' and m['mission']=='room'])
new_arr=n_arrived([m for m in metrics if m['profile']=='measured' and m['mission']=='room'])
phys_pass=sum(m['diagnostic_verdict']=='passed' for m in dynamic)
comparison=('새 구성에서 도착 실행이 늘었습니다.' if new_arr>old_arr else '새 구성에서 방 전체 도착 실행 수가 늘지는 않았습니다.')
physical_claim=('같은 물리 모델은 순간 전신 형상으로 검사한 저속 직선 추종에서 의자 사이를 전신으로 통과했습니다. 자동 경로 선택·추종의 성공 여부는 위 Nav2 결과와 별개입니다.' if phys_pass else '순간 전신 형상 진단에서도 기준을 모두 만족한 전신 통과를 확인하지 못했습니다. 물리적 통과 불가능성을 증명하는 결과는 아닙니다.')
total=metrics+physical+dynamic
max_geometry_error=max(m['geometry_reconstruction_max_error_m'] for m in total)
overlap=sum(m['footprint_overlap_physics_samples'] for m in total);falls=sum(m['fallen_physics_samples'] for m in total);escape=sum(m['envelope_violation_physics_samples'] for m in total)
body=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>Go2 충돌 형상·안전 여유 재검증</title>
<style>body{{margin:0;background:#eef2f1;color:#273730;font:16px/1.85 "Malgun Gothic",sans-serif}}main{{max-width:1140px;margin:auto;background:white;padding:34px}}h1{{font-size:31px;line-height:1.45}}h2{{font-size:23px;margin-top:34px}}.lead{{background:#e8f2ec;border-left:5px solid #388468;padding:16px 22px}}.meta{{color:#64756b;font-size:14px}}.scroll{{overflow:auto}}table{{width:100%;border-collapse:collapse;font-size:14px}}th,td{{text-align:left;padding:10px 8px;border-bottom:1px solid #d6e0d9}}thead{{background:#eff4f0}}img{{max-width:100%;height:auto}}a,summary{{color:#256f65}}summary{{cursor:pointer;padding:10px}}details{{border-top:1px solid #dee6e0;margin-top:12px}}code{{font-size:14px;overflow-wrap:anywhere}}</style><main>
<p class="meta">2026-12-10 · Isaac Sim6.2.0 native PhysX · 제공 Go2 RL 정책 · 실제 기체 접속 없음</p>
<h1>Go2 크기에 맞춘 충돌 형상과<br>의자 사이 직접 통과 재검증</h1>
<div class="lead"><strong>방 전체 도착: 기존 {old_arr}/6, 새 구성 {new_arr}/6.</strong> {comparison}<br>별도 순간 전신 형상·저속 진단: {phys_pass}/2 기준 충족. {physical_claim}</div>
<h2>실제 로봇을 작게 만들지 않고 계획 형상을 바꿈</h2>
<p>공식 Go2 정지 치수는 70×31×40cm입니다. 이 폭을 그대로 계획에 넣으면 보행 중 다리·발을 놓칠 수 있어, 설치된 모델의 실제 충돌체27개를 조사하고 자유 공간에서200Hz로 정지·전진·회전·곡선·후진 범위를 측정했습니다. 원래 로봇의 USD·질량·관절·충돌체·정책은 바꾸지 않았습니다. <a href="https://www.unitree.com/go2/">Unitree 공식 사양</a>.</p>
<div class="scroll"><table><thead><tr><th>구성</th><th>계획용 기본 형상</th><th>패딩</th><th>패딩 포함 길이×폭</th></tr></thead><tbody>
<tr><th>기존</th><td>1.00×0.64m · 기준점 대칭</td><td>각8cm</td><td>1.16×0.80m</td></tr>
<tr><th>측정 기반</th><td>0.91×0.76m · 앞뒤 비대칭</td><td>각3cm</td><td>0.97×0.82m</td></tr></tbody></table></div>
<p><strong>패딩은 줄었지만 폭이 줄어든 결과는 아닙니다.</strong> 현재 제공 RL 정책은 발을 넓게 벌려, 측정 기반 형상은 폭이 더 넓고 길이는 짧습니다. 기준점에 대한 경계는 x=−0.53~+0.38m, y=−0.37~+0.39m입니다. 측정 최대 범위를 cm 단위로 바깥 반올림하고 모델 여유2cm를 포함했습니다. 이는 실물 기체를 실측한 치수가 아닙니다.</p>
<img src="figures/footprints.png" alt="기존과 측정 기반 형상 및 패딩 비교"><img src="figures/collider_snapshots.png" alt="정지 전진 회전에서 실제27개충돌체 경계 투영"><img src="figures/calibration.png" alt="실제 충돌체 보행 범위 시계열">
<p class="meta">개발 단계의 초기1cm 모델 여유에서는 통로 앞 시험 중 후방 범위를 약0.23mm 넘었습니다. 해당 개발 실패와 초기 파생값을 보존하고 최종 시험 전에 모든 방향의 모델 여유를2cm로 고정했습니다. 최종 결과를 본 뒤 범위를 늘려 성공으로 재분류하지 않았습니다.</p>
<h2>관측기 결함의 정정과 영향 검산</h2>
<p>추가 검산에서27개 중22개 충돌체의 저장된 USD extent가 size/radius/height/axis와 일치하지 않음을 발견했습니다. 최초 관측기는 이 표시 경계를 신뢰해 일부 순간 외곽값을 최대 약3.39cm 다르게 계산했습니다. 현재 관측기는 실제 primitive 속성과 변환으로 경계를 직접 계산합니다. 본16회 원시 링크 자세는 그대로 보존하고 정확한 기하로 전 프레임을 재계산했습니다. 실제 전신이 동결 안전 형상을 벗어난 표본은0개이며, calibration 극값·계획 형상과 모든 직접 통과 판정은 유지됐습니다. 따라서 물리 모델·명령·기존16회 경로를 재작성하지 않았습니다.</p>
<p>본16회의 physics_trace.csv 내 body/world 경계 열은 최초 관측값입니다. 실제 기하 판정 근거는 보정 감사와 raw link poses입니다. 위 충돌체 그림·측정 그래프와 추가 저속 진단은 정정 기하를 사용합니다. 과거 소스 SHA와 현재 정정 SHA도 분리했습니다. <a href="observer_correction.json">정정 범위·SHA</a> · <a href="results/primitive_schema_check.json">primitive 속성 대조</a> · <a href="results/primitive_extent_audit.json">전 프레임 영향 감사</a> · <a href="https://openusd.org/release/api/class_usd_geom_cube.html">Cube size 정의</a>.</p>
<h2>동일한 세 배치 · 방 전체 자율 이동12회</h2>
<p>같은 입구 안쪽(0,2.2)m에서 뒤편(11.65,−2.75)m까지 주행했습니다. 기본 통로1.19m, 의자 두 개를 각각15cm 빼면0.89m, 차단 조건은 같은 중앙 통로에 카트형 장애물을 추가합니다. 가구는 주행 시작 전에 배치하며 이전 v3와 좌표·치수가 같습니다.</p>
<div class="scroll"><table><thead><tr><th>조건</th><th>{labels['legacy']}</th><th>{labels['measured']}</th></tr></thead><tbody>{table}</tbody></table></div>
<img src="figures/room_trajectories.png" alt="기존과 새 설정 두 번씩 방 전체 실제 궤적">
<h2>의자 사이로 직접 들어갈 수 있는가</h2>
<p>전체 방의 경로 선택과 통로 자체의 처리를 분리하기 위해, 같은 가구 배치에서 통로 앞(1.8,0.625)m에 +x 방향으로 놓고 출구 뒤(4.8,0.625)m를 목표로 주었습니다. 이4회는 Nav2·속도 상한·센서가 같은 정렬 진단이며, 입구에서 뒤편까지의 자율 성공으로 세지 않습니다.</p>
<div class="scroll"><table><thead><tr><th>Nav2 정렬 시험</th><th>목표 도착</th><th>조건 충족 직접 통과</th></tr></thead><tbody>{direct_table}</tbody></table></div>
<p>중심점 x=3.3m 통과만으로 성공을 세지 않았습니다. 실제 모든 충돌체의 최소 world-x가 의자 끝 x=3.65m를 넘어야 하며, 진입부터 그때까지 전체 투영 범위가 의자 사이 y=0.18~1.07m에 남아야 합니다. 이 판정은 보수적이므로 ‘미확인’이 물리적 통과 불가능성을 뜻하지 않습니다.</p>
<img src="figures/gate_trajectories.png" alt="Nav2 정렬 시험과 별도 저속 직선 진단 궤적">
<h2>계획기를 제외한 별도 물리 진단 · 가드별2회</h2>
<p>{physical_claim} 이 진단은 <strong>Nav2를 사용하지 않고</strong> 같은 저수준 Go2 보행 정책에0.12m/s 전진과 참값 위치·방향을 이용한 직선 추종 회전 명령을 줍니다. 정렬 시작·저속·정확한 위치라는 유리한 조건입니다. 전신이 출구 뒤10cm 여유까지 지나면0명령을 주고1초 정지 구간까지 검사합니다. 전용 line_stopping 상태로 종료하며 Nav2 성공 상태를 만들어 쓰지 않습니다.</p>
<p>physical1/2는 고정된 최대 보행 사각형으로 검사했고, dynamic1/2는 매200Hz 현재27개 충돌체 전체를 포함하는 순간 사각형으로 검사했습니다. <strong>명령 생성기는 같고 안전 정지 가드는 달라진 대조</strong>입니다. 고정 가드가 중단한 공통 구간까지 실제 pose·적용 명령이 일치하는지도 확인했습니다. 고정 가드가 멈춘 때 실제 순간 전신 범위에는 약9cm 간격이 남아 있었습니다. 이 대조는 그 정지의 보수성을 확인하며, Nav2 실패 전체를 단일 원인으로 확정하지 않습니다. 실제 접촉력·접촉 이벤트는 측정하지 않았습니다.</p>
<div class="scroll"><table><thead><tr><th>진단</th><th>독립 판정</th><th>전신 통과[목표 전송 후 s]</th><th>검사 형상 최소간격</th><th>겹침/전도/형상초과 표본</th></tr></thead><tbody>{physical_table}</tbody></table></div>
<p class="meta">순간 형상 진단의 전신 출구 기록 시각은 t=29.26s, 목표 전송은 t=3.00s이므로 전신 통과 경과는26.26초입니다. 정지까지 확인한 종료 경과27.7초와 구분합니다.</p>
<h2>무엇을 동일하게 검사했는가</h2>
<p>기존·새 설정 모두 같은 측정 기반 물리 안전 형상으로 평가합니다. 물리200Hz, 속도 명령10Hz, 명령 상한 전진0.3m/s·회전0.7rad/s, Smac Hybrid-A*·RPP·5cm 격자·최소 계획 회전 반경0.45m는 고정했습니다. 최종16회는 순서를 번갈아 반복하며, 반복 번호는 무작위 물리 seed가 아닙니다. 형상 근사와 패딩을 함께 바꾼 구성의 비교이므로 두 효과를 개별적으로 분리하지 않습니다.</p>
<p>모든200Hz 링크 pose와 고정 충돌체 로컬 경계를 저장하고, 실행기의 벡터 외적 계산과 별도의 회전행렬로 전신 범위를 재구성했습니다. 링크 pose의 기준점과 관측 위치·방향도 대조했습니다. 별도 행렬 재복원의 최대 좌표 오차는 {max_geometry_error:.8f}m입니다. 실제 충돌체가 동결한 안전 형상을 벗어나면 envelope_violation으로 분리하고 성공으로 세지 않습니다. 전 구간 보수적 형상 겹침 {overlap}표본, 전도 기준 초과 {falls}표본, 동결 범위 초과 {escape}표본입니다. 실제 발별 접촉력 측정은 아닙니다. 위 합계에는 고정 최대 사각형 저속 진단의 가드 중단 표본이 포함됩니다. 본16회와 순간 형상 진단의 결과는 각각 별도 표로 구분했습니다.</p>
<p>Nav2 도착은 실제 거리0.35m 이내·성공 상태·0명령이1초 유지되고 이동이5cm 미만인지 독립 확인했습니다. 코드104/105 제어 중단,205 현재 위치 점유,208 유효 경로 없음 등을 원시 로그와 함께 보존합니다. 경로 없음은 물리적 통과 불가능성의 증거가 아닙니다. 현재 행동 트리는 재계획·추종만 수행하며 별도 복구 행동은 없습니다.</p>
<p>정확한 시뮬레이션 pose, 무잡음, 이상적인 자기 몸체 제거를 사용합니다. 센서는721방향×6높이의 실제 PhysX 광선입니다. 가구 정답 위치를 지도에 주지 않습니다. 운영상0.05~0.85m 높이를 장애물로 취급해 테이블 아래 주행을 제외했습니다. 유리의 실제 라이다 광학 실패·사람의 이동·실시간 처리·실물 Go2 SPORT 펌웨어는 검증하지 않았습니다. 계산 중 물리는 대기합니다. 사진은 실측 복원이 아닌 추정 배치입니다.</p>
<p><a href="results/final_verification.json">16회 독립 결과</a> · <a href="results/physical_verification.json">고정 가드 물리 진단</a> · <a href="results/dynamic_verification.json">순간 형상 물리 진단</a> · <a href="results/dynamic_release_audit.json">순간 형상 감사</a> · <a href="results/calibration/summary.json">측정·형상 산정</a> · <a href="results/calibration/bounds.csv">최초 관측 범위·원본</a> · <a href="results/calibration/bounds_schema_reconstructed.csv">primitive 기하 재구성 범위</a> · <a href="protocol.json">동결 규약</a> · <a href="physical_gate_protocol.json">고정 가드 진단 규약</a> · <a href="dynamic_gate_protocol.json">순간 형상 진단 규약</a> · <a href="results/release_audit.json">최종 감사</a> · <a href="results/physical_release_audit.json">별도 물리 진단 감사</a> · <a href="results/footprint_boundary_checks.json">손계산·반례 검사</a> · <a href="results/outcome_diagnosis.json">실제 중단 근거</a></p>
<h2>16회 개별 수치</h2><div class="scroll"><table><thead><tr><th>실행</th><th>판정</th><th>전신 직접 통과</th><th>경과[s]</th><th>목표 거리[m]</th><th>최소 간격[m]</th><th>Nav2 코드</th></tr></thead><tbody>{trial_table}</tbody></table></div>
<p class="meta">경과 시간은 목표 전송 이후 시뮬레이션 시간입니다. 도착 시간은 실패 실행에 정의하지 않습니다. 최소 간격은 공통 보수적 형상 기준이며 각 발의 실제 거리와 구분합니다. 각 조건2회는 통계적 성공률 보장이 아닙니다. 저속 진단은 동일한 결정적 궤적이 재현됐으며 새 무작위 seed 검증이 아닙니다.</p>
<h2>실제 장면·영상·원시 기록</h2><p>빨강은 실제 이동, 파랑은 계획 또는 직선 진단 기준선입니다. 선이 목적지에 닿아도 실제 도착을 뜻하지 않습니다.</p>{media}
<h2>재실행과 자료</h2><p>정본: <code>D:\\IsaacSim\\projects\\isaac_go2_deepc\\navigation_footprint_v4</code>. 기존v3와실물코드는수정하지않았습니다. <a href="README_ko.txt">실행·파일 안내</a> · <a href="sources.json">기술 출처</a> · <a href="artifact_manifest.json">최종 원시자료 SHA256</a> · <a href="https://openusd.org/release/api/class_usd_geom_b_box_cache.html">USD 충돌체 경계 계산</a>.</p></main></html>'''
(HERE/'report.html').write_text(body,encoding='utf-8')
print('COMPARISON_REPORT_WRITTEN',old_arr,new_arr,phys_pass)
