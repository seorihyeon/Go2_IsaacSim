"""Generate a self-contained offline report from verified, preserved trial data."""
import csv,json,math
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parent
D=R/'results'
read=lambda f:json.loads((D/f).read_text())
def rows(f):
    with (D/f).open(encoding='utf-8-sig') as stream:return list(csv.DictReader(stream))
S=read('summary.json');E=read('event_summary.json')['summary'];B=read('paired_time.json');T=B['summary']
H=read('envelope_details.json');ts=rows('trials.csv')
N=['piece','mlp','imm','branch'];G=['reverse_near','reverse_goal','lateral_goal']
names=dict(zip(N,['Piecewise ARX','MLP-NARX','기존 IMM','모드별 비용 IMM']))
colors=dict(zip(N,['#265bc2','#007767','#8b4cb8','#bb481e']))
goals=dict(zip(G,['뒤 0.45 m','뒤 0.90 m','옆 1.00 m']))
def model(n):return f'<strong style="color:{colors[n]}">{names[n]}</strong>'
def link(p,t):return f'<a href="{p}">{t}</a>'
def table(headers,data):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+h+'</th>' for h in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join(f'<td>{v}</td>' for v in r)+'</tr>' for r in data)+'</tbody></table></div>'
def pct(v):return '—' if v is None else f'{100*v:.1f}%'
def ms(x):return f'{x:.2f}'
def summary(n):return S[n]['all']
def ratio(n,k):return str(summary(n)[k])+'/9'
def frac(v,total):return f'{v}/{total} · {pct(v/total)}'
def eventtab(k):
    out=[]
    for n in N[:3]:
        r=E[n][k]
        out.append([model(n) if n!='imm' else '공통 IMM',frac(r['tp']+r['tn'],r['n']),frac(r['tp'],r['tp']+r['fn']),f"{r['fp']}/{r['fp']+r['tn']}",pct(r['balanced']),pct(r['precision']),'—' if not r['tp'] else f"{r['timing_mae_s']:.3f} s"])
    return table(['모델','정확도','실제 전환 검출','오경보','균형 정확도','정밀도','시점 MAE'],out)
def plot(seed,g):
    series={}
    for t in ts:
        if t['mission']!=g or int(t['seed'])!=seed:continue
        f=t['name'];a=read(f+'/result.json');xy=a['goal_xy'];t0=a['goal_time']
        data=np.array([[float(r['t'])-t0,math.dist(xy,[float(r['x']),float(r['y'])])] for r in rows(f+'/physics_trace.csv') if float(r['t'])>=t0])
        series[t['model']]=np.vstack([data[::10],data[-1]])
    end=math.ceil(max(v[-1,0] for v in series.values())/2)*2
    high=max(.5,math.ceil(max(v[:,1].max() for v in series.values())*4)/4)
    X=lambda x:36+274*x/end;Y=lambda y:174-144*y/high
    svg=f'<figure><figcaption>{goals[g]}</figcaption><svg viewBox="0 0 332 208" role="img" aria-label="목표까지 남은 거리"><rect x="36" y="{Y(.25)}" width="274" height="{174-Y(.25)}" fill="#e3f3ee"/>'
    for y in np.arange(0,high+.01,.25):
        svg+=f'<path d="M36 {Y(y)}H310" stroke="#c2d0d9"/><text x="29" y="{Y(y)+4}" text-anchor="end">{y:g}</text>'
    for x in range(0,end+1,max(2,end//4)):
        svg+=f'<text x="{X(x)}" y="194" text-anchor="middle">{x}s</text>'
    for n,a in series.items():
        pts=' '.join(f'{X(u):.1f},{Y(v):.1f}' for u,v in a)
        svg+=f'<polyline points="{pts}" stroke="{colors[n]}" stroke-width="2.5" fill="none"/><circle cx="{X(a[-1,0])}" cy="{Y(a[-1,1])}" r="4" fill="{colors[n]}"><title>{names[n]} {a[-1,1]*100:.2f} cm</title></circle>'
    return svg+'</svg></figure>'
def charts():
    return ''.join(f'<section id="s{seed}" class="graphs" '+('hidden' if seed!=9761 else '')+'>'+''.join(plot(seed,g) for g in G)+'</section>' for seed in [9761,9762,9763])
def status(t):
    if t['strict25']=='True':return '25 cm 통과'
    if t['operational_success']=='True':return '도달 후 25 cm 초과'
    return {'navigation_aborted':'주행 중단','envelope_violation':'외곽 이탈','timeout':'시간 초과'}.get(t['verdict'],t['verdict'])
def times(n):
    a=summary(n);b=T[n];z=a['core']
    return [model(n),ms(b['median']),ms(b['p95']),ms(z['med']),f"{z['low']:.1f}–{z['high']:.1f}",ms(a['p95']['med']),f"{a['over100']}/{a['frames']}"]
def detail(t):
    f='results/'+t['name']+'/'
    return [t['seed'],goals[t['mission']],model(t['model']),status(t),f"{float(t['final_m'])*100:.2f}",t['body_stall_s'],f"{float(t['navigation_s']):.1f}",ms(float(t['median_ms'])),link(f+'navigation.gif','영상')+' · '+link(f+'trace.csv','명령')+' · '+link(f+'selection_audit.json','검증')]
def box(n):
    t=summary(n)
    return [model(n),ratio(n,'strict25'),ratio(n,'operational_success'),str(t['body_stall_s'])+' s',ms(T[n]['median']),ms(t['core']['med'])]
def target(n):
    return [model(n)]+[f"{S[n][g]['strict25']}/3 ({S[n][g]['operational_success']}/3)" for g in G]+[f"{summary(n)['final']['med']*100:.2f} cm",f"{summary(n)['time']['med']:.1f} s"]
def pairs():
    data=rows('initial_pairs.csv')
    return table(['Seed','목표','달라진 비용 수','비용 차이 중앙값','가중치 변동 거리','첫 평면 명령 차이','첫 회전 명령 차이'],
        [[r['seed'],goals[r['mission']],r['changed'],f"{float(r['median_cost_delta']):.3f}",f"{float(r['probability_tv']):.3f}",f"{float(r['dv_xy']):.5f}",f"{float(r['dw']):+.5f}"] for r in data])
def rear():
    out=[]
    for g in G[:2]:
        for seed in ['9761','9762','9763']:
            q={r['model']:r for r in ts if r['seed']==seed and r['mission']==g}
            def trial(n):
                a=q[n];return f"{status(a)} · {100*float(a['final_m']):.1f} cm"
            out.append([goals[g],seed,trial('imm'),q['imm']['body_stall_s'],trial('branch'),q['branch']['body_stall_s']])
    return table(['목표','Seed','기존 IMM','정체 s','모드별 비용 IMM','정체 s'],out)
def replay():
    q=rows('goal_replay.csv')
    data=[]
    for n in ['imm','branch']:
        a=[r for r in q if r['controller']==n and r['stall']=='True']
        if not a:continue
        data.append([model(n),len(a)]+[f"{np.median([float(r[k]) for r in a]):.2f}" for k in ['actual_gain_cm','imm_gain_cm','branch_gain_cm']]+[pct(float(np.median([float(r['w_stall']) for r in a])))])
    return table(['명령 출처','정체 구간 수','실측 cm','기존 예측 cm','모드별 예측 cm','정체 모드 가중치'],data)
def render():
    html=(R/'template.html').read_text(encoding='utf-8-sig')
    def put(k,x):
        nonlocal html
        assert '@'+k+'@' in html,k
        html=html.replace('@'+k+'@',str(x))
    put('MAIN',table(['예측 모델','최종 25 cm','도달·정지','몸통 정체','예측 ms','MPPI ms'],[box(n) for n in N]))
    put('ENTRY',eventtab('entry'));put('EXIT',eventtab('exit'))
    put('PAIRS',pairs());put('REAR',rear())
    put('GOALS',table(['모델','뒤 0.45 m','뒤 0.90 m','옆 1 m','최종 오차 중앙값','성공 시간 중앙값'],[target(n) for n in N]))
    put('LEGEND','　'.join(map(model,N)));put('CHARTS',charts());put('REPLAY',replay())
    put('TRIALS',table(['Seed','목표','모델','판정','잔여 cm','정체 s','종료 s','중앙 ms','원본'],[detail(t) for t in ts]))
    put('TIME',table(['모델','예측 중앙','예측 P95','MPPI 중앙','9회 중앙값 범위','MPPI P95¹','100 ms 초과'],[times(n) for n in N]))
    put('SAFE',table(['모델','물리 표본','겹침','넘어짐','외곽 이탈','명령 크기 위반','일반 변화율 위반','정지 예외'],[[model(n)]+[summary(n)[k] for k in ['n_phys','collision_samples','fall_samples','envelope_samples','magnitude_errors','rate_errors','zero_exceptions']] for n in N]))
    put('EXCEED',' '.join(f"{h['trial'].split('_')[0][4:]} {names[h['trial'].split('_')[1]]}의 {goals[next(g for g in G if g in h['trial'])]} 시험에서 {h['link'].split('/')[-1]} 외곽이 최대 {h['max_mm']:.2f} mm 벗어났다. 장애물과의 최소 간격은 {h['min_gap']:.2f} m였다." for h in H))
    put('FRAMES',sum(summary(n)['frames'] for n in N));put('DELTA',f"{max(B['max_delta'].values()):.2g}")
    for k,v in json.loads((R/'findings.json').read_text(encoding='utf-8-sig')).items():put(k,v)
    (R/'report.html').write_text(html,encoding='utf-8')
if __name__=='__main__':render()
