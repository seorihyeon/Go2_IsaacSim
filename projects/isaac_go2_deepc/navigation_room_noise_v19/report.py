"""Render only the confirmed runs. Everything needed for playback is embedded."""
from room_results import R,D,load,SCENARIOS,csv,json
from layout import build_layout
import re
names=dict(baseline='기본 배치',pulled_chairs='의자 인출',blocked_main='주통로 차단',hold='정체 시험')
def layout(s):
    out=[]
    for item in build_layout(s):
        c={'desktop':'desk','seat':'seat','back':'back','frame':'back','pillar':'back','blocker':'blocker'}.get(item['family'])
        if not c:continue
        if s=='pulled_chairs' and item['name'] in ['FrontChair1_Seat','CommunalChair2_0_Seat']:c='shift'
        out.append([c,*item['center'][:2],*item['size'][:2]])
    assert len([x for x in out if x[0]=='desk'])==5 and len([x for x in out if x[0] in ('seat','shift')])==23
    return sorted(out,key=lambda a: ['seat','shift','desk','back','blocker'].index(a[0]))
def table(labels,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join(f'<th>{x}</th>' for x in labels.split('|'))+'</tr></thead><tbody>'+''.join('<tr>'+''.join(f'<td>{x}</td>' for x in row)+'</tr>' for row in rows)+'</tbody></table></div>'
from compare import REFERENCE,mean,records
def one(x):return '—' if x is None else f'{float(x):.1f}'
def pair(a,b):return one(a)+' → '+one(b)
def yes(x):return '<span class="good">성공</span>' if x else '<span class="bad">실패</span>'
def way(r):
    if r['status']=='envelope_violation':return '형상 이탈 중단'
    return '의자 사이' if r['direct'] else {'outer_aisle':'외곽','central_aisle':'중앙','not_reached_gate':'진입 전','other':'기타'}[r['route']]
def label(row):return names[row['scenario'] if row['kind']=='room' else 'hold']
def line(c,d):
    return [label(d),d['seed'],way(c)+' → '+way(d),pair(c['gap_cm'],d['gap_cm']),pair(c['final_cm'],d['final_cm']),
            yes(c['success'])+' → '+yes(d['success']),yes(c['strict25'])+' → '+yes(d['strict25']),
            pair(c['seconds'],d['seconds']),f'<a href="results/{d["name"]}/navigation.gif">영상</a>']
def render():
    items=load(D/'playback.json');s=load(D/'comparison.json')
    old=s['ideal'];new=s['noisy'];assert old['n']==new['n']==6
    room=[(i['ideal']['summary'],i['noisy']['summary']) for i in items if i['kind']=='room']
    h,=[i for i in items if i['kind']=='hold'];hc=h['ideal']['summary'];hd=h['noisy']['summary']
    worst=min((b for _,b in room),key=lambda x:x['gap_cm'])
    lead=f"Navfn + Piecewise ARX MPPI로 책상 5개와 의자 23개 사이를 주행했다. 기존 무잡음 기록과 새 관측 오차 시험을 배치별로 두 번씩 비교했다. 아래 수치는 무잡음 → 관측 오차 순서다."
    def fraction(k):return f"{old[k]}/6 → {new[k]}/6"
    count=new['matched_n']
    lead+=f" 위치 오차는 양쪽에서 모두 Nav2가 도착을 선언한 {count}쌍을 비교했다."
    metrics=''.join(f'<div><span>{k}</span><b>{v}</b></div>' for k,v in [
        ('도달·정지 35 cm',fraction('success')),('최종 25 cm 이내 성공',fraction('strict25')),
        ('최소 간격 · cm',pair(old['gap_cm']['minimum'],new['gap_cm']['minimum'])),
        ('평균 최종 오차 · cm',pair(old['final_cm']['mean'],new['final_cm']['mean']))])
    summary=[]
    for key,name in [('gap_cm','주행별 최소 간격 cm'),('final_cm','최종 위치 오차 cm'),('max_zero_movement_cm','정지 중 최대 변위 cm'),('seconds','주행 시간 s')]:
        a=old[key];b=new[key]
        summary.append([name,*[pair(a[k],b[k]) for k in ['mean','sd','minimum','maximum']]])
    ag=table('지표|평균|표본 표준편차|최솟값|최댓값',summary)
    ag+=f'<p class="small">간격은 중단 전 기록까지 포함한 6쌍의 관찰 최솟값이다. 나머지 연속 지표는 양쪽에서 도착한 {count}쌍으로 집계했다. 중단 시험의 종료 거리는 아래 주행별 표에만 남겼다.</p>'
    ag+=table('도달·정지 세부 기준|무잡음|관측 오차',[[caption,f"{old[k]}/6",f"{new[k]}/6"] for k,caption in [('nav_success','Nav2 도착 선언'),('within35','최종 위치만 35 cm 이내'),('within25','최종 위치만 25 cm 이내'),('success','실제 35 cm 이내 및 안정 정지'),('strict25','실제 25 cm 이내 및 안정 정지')]])
    note=f"관측 오차를 넣은 뒤 최소 간격이 줄어든 주행은 6회 중 {s['change_gap_cm']['smaller']}회였다. 가장 가까웠던 지점은 {label(worst)} seed {worst['seed']}의 {worst['at_s']:.3f}초로 {worst['nearest']}와의 간격이 {worst['gap_cm']:.1f} cm였다. 충돌 사각형 겹침 {new['overlaps']}표본, 넘어짐 {new['falls']}표본, 로봇 충돌 형상 이탈 {new['envelope']}표본을 기록했다."
    common=[(a,b) for a,b in room if a['nav_success'] and b['nav_success']]
    low1=min(c['gap_cm'] for c,d in common);low2=min(d['gap_cm'] for c,d in common)
    note+=f" 양쪽 모두 도착한 {count}쌍의 최솟값은 {low1:.1f} → {low2:.1f} cm였다. 배치당 2개 seed만 시험했기 때문에 여유가 늘었다고 일반화할 수 없다."
    headers='배치|seed|경로|최소 간격 cm|종료 거리 cm|도달·정지|25 cm|시간 s|기록'
    for j in items:
        inc=j['noisy']['incident']
        if inc is None or j['kind']!='room':continue
        detail=next(r for r in load(D/'envelope_details.json') if r['trial']==j['name'])
        link={'RR_foot':'오른쪽 뒷발','RL_foot':'왼쪽 뒷발','FR_foot':'오른쪽 앞발','FL_foot':'왼쪽 앞발'}.get(detail['link'].split('/')[-1],detail['link'])
        note+=f"<p><b>{label(j)} seed {j['seed']} 중단</b>　출발 {inc['t']:.3f}초부터 {inc['count']}개 물리 표본에서 {link}의 충돌체 경계가 사각형을 최대 {inc['max_mm']:.2f} mm 벗어났다. 당시 사각형과 장애물 간격은 최소 {inc['gap_cm']:.1f} cm였다. 돌출을 빼도 계산상 {inc['lower_cm']:.1f} cm 이상 남았다. 형상 감시 규칙에 따라 주행을 중단했고 미도달로 집계했다.</p>"
    trials=table(headers,[line(c,d) for c,d in room])
    checks_by_run=[]
    for c,d in room:
        n=d['name']
        a=load(D/n/'selection_audit.json')
        t0=load(D/n/'result.json')['goal_time']
        hits=[z['t']-t0 for z in a['frames'] if z['status']==4]
        if hits:
            checks_by_run.append([label(d),d['seed'],len(hits),one(min(hits)),one(max(hits)),a['summary']['rate_exception_reasons'].get('fresh:4',0)])
    if checks_by_run:
        aggr=load(D/'summary.json')
        prior=load(REFERENCE/'results'/'summary.json')
        trials+=f"<div class='note'>MPPI가 최종 예측 경로의 충돌 검사 때문에 속도를 0으로 바꾼 제어 주기가 무잡음 {prior['guard_stops']}회에서 관측 오차 조건 {aggr['guard_stops']}회로 늘었다. 한 번의 정지가 여러 주기 이어질 수 있다. 실제 접촉이나 4초 정체에 따른 재계획과 구별해야 한다.</div>"
        trials+=table('충돌 예방 정지 발생 배치|seed|제어 주기 수|최초 s|마지막 s|즉시 정지 변화율 예외',checks_by_run)
    trials+='<p class="small">‘의자 사이’는 충돌체 전체가 좌판 사이의 띠 안에서 통과한 경우다. ‘중앙’은 몸통 중심이 중앙을 지났으나 전체 충돌체가 그 띠를 유지하지 않은 경우다.</p>'
    stops=table('배치|seed|추정 거리 cm|실제 거리 cm|실제 − 추정 cm|이후 거리 변화 cm|최종 실제 cm|정지 중 최대 변위 cm',
                [[label(d),d['seed'],*[one(d[k]) for k in ['indicated_cm','true_trigger_cm','trigger_error_cm','drift_cm','final_cm','max_zero_movement_cm']]] for _,d in room if d['nav_success']])
    real=[b for _,b in room if b['indicated_cm'] is not None]
    msg=f"최종 오차가 더 커진 경우는 {s['change_final_cm']['larger']}/{count}회였다. 관측 오차 조건에서 Nav2 성공은 {new['nav_success']}/6회였고 실제 최종 25 cm 이내 성공은 {new['strict25']}/6회였다."
    for c,d in room:
        if d['nav_success'] and d['max_zero_movement_cm']>5:
            msg+=f"<p><b>{label(d)} seed {d['seed']}</b>에서 영 명령 후 {d['first_over5_s']:.3f}초에 5 cm 이동 한도를 넘었다. 최대 변위는 무잡음 {c['max_zero_movement_cm']:.2f} cm에서 관측 오차 조건 {d['max_zero_movement_cm']:.2f} cm가 됐다. 정지 기준 미달로 집계했다.</p>"
    if real:
        ahead=sum(b['indicated_cm']>b['true_trigger_cm'] for b in real)
        avg=mean(b['indicated_cm']-b['true_trigger_cm'] for b in real)
        msg+=f"<p>정지 명령 시점에 제어기가 목표를 실제보다 멀게 추정한 경우는 {len(real)}회 중 {ahead}회였다. 추정 거리에서 실제 거리를 뺀 값은 평균 {avg:+.1f} cm였다. 이번에는 실제로 목표에 더 가까이 간 뒤 정지 명령이 나간 경우가 많았다. 오차 방향이 반대일 때도 정지 정확도가 좋아진다고 해석하기 어렵다.</p>"
        biggest=max(real,key=lambda b:abs(b['trigger_error_cm']))
        msg+=f" 정지 명령 시 추정 거리와 실제 거리의 차이가 가장 큰 시행은 {label(biggest)} seed {biggest['seed']}였다. 제어기가 본 거리는 {biggest['indicated_cm']:.1f} cm, 실제 거리는 {biggest['true_trigger_cm']:.1f} cm였고 정지 후 최종 거리는 {biggest['final_cm']:.1f} cm였다."
    rows=[[label(i),i['seed'],*[one(i['noise'][k]) for k in ['xy_rmse_cm','xy_max_cm','yaw_rmse_deg','laser_rmse_cm']],f"{float(i['noise']['drop_pct']):.2f}"] for i in items]
    noise=table('배치|seed|위치 RMSE cm|위치 최대 cm|방향 RMSE °|거리 RMSE cm|유효 반사 누락 %',rows)
    noise+='<p class="small">RMSE는 참값과의 차이를 제곱해 평균한 뒤 제곱근을 구한 값이다. 거리 오차 계산에서는 미검출과 무반사 방향을 제외했다.</p>'
    checks=f"일반 주행에서 물리 {new['phys']:,}표본과 최적화 {new['frames']:,}회를 확인했다. 일반 변화율 초과 {new['normal_rate']}건, 즉시 정지 변화율 예외 {new['terminal_steps']}건이다. 시뮬레이터의 위치는 장애물 판정과 관측 생성에 사용했고 제어기에는 추정값만 보냈다."
    hold=table(headers,[line(hc,hd)])
    ev=load(D/'replans.json');detail=[e for e in ev if e['name']==hd['name']]
    recovery=f"일반 주행 중 정체 재계획은 {new['replans']}회다. 별도 강제 정지 시험의 재계획 요청은 무잡음 {hc['replans']}회, 관측 오차 조건 {hd['replans']}회였다."
    t0=load(D/hd['name']/'result.json')['goal_time']
    if detail:
        e=detail[0]
        recovery+=f" 관측 오차 조건에서 목표 전송 {e['t']-t0:.1f}초 뒤 같은 목적지를 다시 요청했다."
        if e['confirmed']:recovery+=f" {e['plan_time']-t0:.1f}초에 새 경로를 확인했다."
    links=[('results/quality.csv','설정·후보 검증'),('results/envelope_details.json','형상 이탈 기록'),('REPRODUCE_ko.md','재현 방법'),('results/paired.csv','짝별 비교 CSV'),('results/endpoint.csv','정지 분석 CSV'),('results/noise.csv','관측 오차 CSV'),
           ('results/closest.csv','최근접 물체'),('results/replans.json','재계획'),('results/comparison.json','집계 JSON'),
           ('protocol.json','고정 조건'),('observation_noise.py','관측 코드'),('../'+REFERENCE.name+'/report.html','무잡음 보고서')]
    files=' · '.join(f'<a href="{p}">{name}</a>' for p,name in links)
    data=dict(rooms={k:layout(k) for k in SCENARIOS},trials=items)
    values=dict(LEAD=lead,METRICS=metrics,COMPARISON=ag,INTERPRET=note,TRIALS=trials,STOPS=stops,STOPDETAIL=msg,NOISE=noise,CHECKS=checks,HOLD=hold,RECOVERY=recovery,FILES=files,
        DATA=json.dumps(data,ensure_ascii=False,separators=(',',':'),allow_nan=False),JS=(R/'player.js').read_text(encoding='utf-8-sig'))
    body=(R/'page.html').read_text(encoding='utf-8-sig')
    for k,v in values.items():
        assert body.count('@'+k+'@')==1
        body=body.replace('@'+k+'@',v)
    assert not re.search('@[A-Z_]+@',body)
    (R/'report.html').write_text(body,encoding='utf8')
    print(note,msg,recovery,sep='\n')
if __name__=='__main__':render()
