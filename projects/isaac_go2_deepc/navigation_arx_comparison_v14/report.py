from aggregate import *
from pathlib import Path
from analyze import read_rows
import json,csv,html
loadjson=lambda p:json.loads((results/p).read_text())
trials=list(csv.DictReader((results/'trials.csv').open(encoding='utf-8-sig')))
assert len(trials)==36
total=loadjson('summary.json');predict=loadjson('predictions.json');fore=predict['models']
timing=loadjson('paired_time.json')['summary']
boot=loadjson('episode_bootstrap.json')['difference']['piece']
safety=loadjson('envelope_details.json')
label=dict(zip(names,['ARX','Polynomial ARX','Piecewise ARX','MLP-NARX']))
color=dict(zip(names,['#3b63bf','#bf5823','#08796f','#8b42a5']))
gl=dict(zip(goals,['뒤 0.45m','뒤 0.90m','옆 1m']))
seeds=[9141,9142,9143]
page=(R/'page.html').read_text(encoding='utf-8')
def put(key,value):
    global page
    mark='@@'+key+'@@';assert page.count(mark)==1,key
    page=page.replace(mark,value)
def table(cols,rows):
    return '<div class="wrap"><table><thead><tr>'+''.join('<th>'+v+'</th>' for v in cols.split('|'))+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(v)+'</td>' for v in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def cm(x):return f'{100*float(x):.2f}'
def pct(x):return f'{100*x:.1f}%'
def fmt(n):return f'<b style="color:{color[n]}">{label[n]}</b>'
def stat(n,k):return total[n]['all'][k]
def ratio(n,k):return f'{stat(n,k)}/9'
def link(path,title):return f'<a href="{path}">{title}</a>'
def bar(x):return f'<span class="bar" style="--v:{pct(x)}">{pct(x)}</span>'
put('SUMMARY',table('모델|위치 오차|정체 재현율|도달·정지|최종 25cm|단독 예측',[
    [fmt(n),cm(fore[n]['xy']['30']['median'])+' cm',bar(fore[n]['stall']['sensitivity']),ratio(n,'operational_success'),ratio(n,'strict25'),f"{timing[n]['median']:.2f} ms"] for n in names]))
put('GOALS',table('목표|'+('|'.join(label.values())),[[gl[g]]+[f"{total[n][g]['operational_success']}/3　·　{total[n][g]['strict25']}/3" for n in names] for g in goals]))
put('LEGEND',''.join(fmt(n) for n in names))
def chart(g,seed):
    group=[r for r in trials if r['mission']==g and int(r['seed'])==seed]
    paths={};samples=[]
    for r in group:
        f=results/r['name']
        scene=json.loads((f/'scene_geometry.json').read_text())
        start=np.array(scene['start']);goal=np.array(scene['goal'])-start
        pts=np.array([[z['x'],z['y']] for z in read_rows(f/'physics_trace.csv')])[599:]-start
        paths[r['model']]=pts
        samples.extend(pts)
    assert len(paths)==4
    bounds=np.vstack((samples,goal-.25,goal+.25,[0,0]))
    mid=(bounds.max(0)+bounds.min(0))/2
    scale=min(266/max(np.ptp(bounds[:,0]),.01),215/max(np.ptp(bounds[:,1]),.01))
    def screen(pt):return [161+scale*(pt[0]-mid[0]),128-scale*(pt[1]-mid[1])]
    x,y=screen(goal)
    svg=f'<svg role="img" aria-label="{gl[g]} seed {seed}" viewBox="0 0 322 270"><circle cx="{x}" cy="{y}" r="{scale*.25}" fill="#dce5ef" stroke="#acbdcc" stroke-dasharray="4 3"/><path d="M{x-5},{y}h10M{x},{y-5}v10" stroke="#112b47" stroke-width="2"/>'
    for n in names:
        pts=paths[n];p=np.vstack((pts[::6],pts[-1]));coords=' '.join('%.2f,%.2f'%tuple(screen(z)) for z in p)
        x,y=screen(pts[-1])
        svg+=f'<g><title>{label[n]} · {cm(np.linalg.norm(pts[-1]-goal))}cm</title><polyline fill="none" stroke="{color[n]}" stroke-width="2" opacity=".88" points="{coords}"/><circle cx="{x}" cy="{y}" r="4" stroke="white" fill="{color[n]}"/></g>'
    svg+=f'<path d="M22,250h{.2*scale}" stroke="#243c54" stroke-width="2"/><text x="{28+.2*scale}" y="254" fill="#405675" font-size="12">0.2 m</text></svg>'
    return '<div class="chart"><h3>'+gl[g]+'</h3>'+svg+'</div>'
put('PATHS',''.join(f'<div data-seed="{seed}"'+(' hidden' if i else '')+'><div class="grid">'+''.join(chart(g,seed) for g in goals)+'</div></div>' for i,seed in enumerate(seeds)))
def status(r):
    if r['strict25']=='True':return '<b class="ok">25cm 충족</b>'
    if r['operational_success']=='True':return '도달 후 25cm 초과'
    return '<b class="flag">'+{'navigation_aborted':'주행 중단','envelope_violation':'형상 이탈'}.get(r['verdict'],r['verdict'])+'</b>'
put('TRIALS',table('seed|목표|모델|결과|최종 cm|종료 s|몸통 정체 s|최적화 ms|기록',[
    [r['seed'],gl[r['mission']],fmt(r['model']),status(r),cm(r['final_m']),f"{float(r['navigation_s']):.1f}",r['body_stall_s'],f"{float(r['median_ms']):.1f}",link('results/'+r['name']+'/navigation.gif','GIF')+' · '+link('results/'+r['name']+'/trace.csv','CSV')] for r in sorted(trials,key=lambda r:(r['seed'],goals.index(r['mission']),names.index(r['model'])))]))
counts=lambda n,d:sum(r['model']==n and r['operational_success']=='True' and float(r['final_m'])<=d for r in trials)
put('BOUNDARY','<h3>최종 오차 기준에 따른 성공 횟수</h3>'+table('모델|24cm|25cm 기본|26cm|주행 시간 중앙값 [범위] s|몸통 정체 합계 s',[
    [fmt(n)]+[str(counts(n,d))+'/9' for d in [.24,.25,.26]]+[f"{v['med']:.1f} [{v['low']:.1f}–{v['high']:.1f}]",stat(n,'body_stall_s')] for n in names for v in [stat(n,'time')]])+'<p class="note">24cm와 26cm는 민감도 확인용이다. 시간은 도달·정지 성공 시행에서 목표 전송부터 제어 루프 종료까지의 시뮬레이션 시간이다. 정지 확인은 포함하고 추가 물리 관측 1.15초는 제외한다.</p>')
cnt=lambda k:sum(stat(n,k) for n in names)
safety_text=' '.join([f"{label[r['trial'].split('_')[1]]} {r['trial'][4:8]}의 {gl[next(g for g in goals if g in r['trial'])]}에서 {r['link'].split('/')[-1]} 형상이 {r['count']}개 물리 표본에서 경계를 벗어났다. 최대 이탈은 {r['max_mm']:.2f}mm다." for r in safety])
put('SAFETY',safety_text+f" 전체 {cnt('n_phys'):,}개 물리 표본에서 장애물과의 외곽 겹침 {cnt('collision_samples')}건, 전도 {cnt('fall_samples')}건, 일반 명령 크기·변화율 위반 {cnt('rate_errors')+cnt('magnitude_errors')}건이었다. 비상·종료 영 명령의 변화율 예외 {cnt('zero_exceptions')}건은 따로 집계했다.")
put('FORECAST',table('모델|0.1초 중앙 cm|1초 중앙 cm|3초 중앙 cm|3초 P90 cm|3초 RMSE cm|정체만 P90 cm',[
    [fmt(n)]+[cm(m['xy'][k]['median']) for k in ['1','10','30']]+[cm(m['xy']['30'][k]) for k in ['p90','rmse']]+[cm(m['stall_error']['p90'])] for n,m in fore.items()]))
put('STALL',table('모델|정체 적중|정체 누락|오경보|재현율|정밀도|정확도|균형 정확도',[
    [fmt(n),a['tp'],a['fn'],a['fp']]+[pct(a[k]) for k in ['sensitivity','precision','accuracy','balanced']] for n in names for a in [fore[n]['stall']]]))
put('UNCERT',f"창이 겹치므로 12개 에피소드 단위로 짝을 유지해 3,000회 재표집했다. MLP에서 Piecewise의 값을 뺀 차이의 95% 백분위 구간은 위치 오차 중앙값 {cm(boot['mlp_minus_other_median_m'][0])}~{cm(boot['mlp_minus_other_median_m'][2])}cm, 정체 재현율 {100*boot['mlp_minus_other_recall'][0]:.1f}~{100*boot['mlp_minus_other_recall'][2]:.1f}%p다. 두 구간 모두 0을 포함한다. 명령 유형당 2회라 불확실성이 크다.")
families=['후진 단계 변화','세 축 혼합 후 정지·후진','후진·횡이동에 회전 추가·제거','회전에 후진·횡이동 순차 추가','전진·정지·후진·혼합','무작위 명령 유지']
def cell(n,i):
    episodes=[fore[n]['by_episode'][str(24101+i+k)] for k in (0,6)]
    return str(sum(e['stall']['tp'] for e in episodes))+'/'+str(sum(e['stall']['tp']+e['stall']['fn'] for e in episodes))+' · '+' / '.join(cm(e['xy3']['p90']) for e in episodes)
put('FAMILIES','<p>각 칸은 정체 적중 수/실제 정체 수와 두 에피소드의 3초 위치 오차 P90(cm)이다. 0/0은 실제 정체가 없었다는 뜻이다.</p>'+table('유형|'+('|'.join(label.values())),[[f]+[cell(n,i) for n in names] for i,f in enumerate(families)]))
replay=list(csv.DictReader((results/'applied_replay.csv').open(encoding='utf-8-sig')))
put('REPLAY',table('구간|주행 수|창 수|'+('|'.join(label.values())),[[str(int(k)//10)+'초',s[0]['runs'],s[0]['n']]+[cm(r['median'])+' cm' for r in s] for k in ['10','30'] for s in [[r for r in replay if r['steps']==k]]])+'<p class="note">위치 오차 중앙값을 표시했다.</p>'+ (R/'evidence/replay_note.txt').read_text(encoding='utf-8'))
put('TIME',table('모델|단독 중앙 ms|단독 P95 ms|주행 후보 생성·예측 ms|전체 중앙 ms|전체 P95 ms|100ms 초과',[
    [fmt(n)]+[f'{v:.2f}' for v in [timing[n]['median'],timing[n]['p95'],stat(n,'generate')['med'],stat(n,'core')['med'],stat(n,'p95')['med']]]+[f"{stat(n,'over100')}/{stat(n,'frames')}"] for n in names]))
for k in ['DESIGN','TAKEAWAY','INTERPRET']:put(k,(R/'evidence'/(k.lower()+'.txt')).read_text(encoding='utf-8'))
put('LINKS',''.join(link(path,title) for path,title in [('README_ko.txt','재현 안내'),('protocol.json','시험 계획'),('results/trials.csv','주행 36회'),('results/prediction_windows.csv','예측 원자료'),('results/prediction_episodes.csv','에피소드별 결과'),('results/stall_replay.csv','정체 구간 재생'),('results/paired_time.csv','단독 시간'),('results/paired_time.json','수치 검증'),('evidence/fit.json','모델 선택'),('evidence/runtime.json','실행 설정 확인'),('results/summary.json','집계 결과')]))
assert '@@' not in page
(R/'report.html').write_text(page,encoding='utf-8')
