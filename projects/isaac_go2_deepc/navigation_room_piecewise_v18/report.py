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
def fmt(r,key,scale=1,digit=1):return f'{float(r[key])*scale:.{digit}f}'
def yn(r,key):return '성공' if r[key]=='True' else '실패'
def route(r):
    if r['direct_gate']=='True':return '의자 사이 직접 통과'
    return dict(outer_aisle='외곽 우회',other='기타',central_aisle='중앙 진입',not_reached_gate='통로 미도달')[r['route']]
def room(r):return r['scenario'] if r['kind']=='room' else 'hold'
def line(r):
    n=r['name']
    return [names[room(r)],r['seed'],yn(r,'operational_success'),route(r),fmt(r,'seconds'),fmt(r,'path_m',1,2),fmt(r,'error_m',100),fmt(r,'gap_m',100),yn(r,'strict25'),r['confirmed']+'/'+r['replans'],f'<a href="results/{n}/navigation.gif">영상</a> · <a href="results/{n}/selection_audit.json">검사</a>']
def render():
    rows=list(csv.DictReader((D/'trials.csv').open(encoding='utf-8-sig')))
    a=load(D/'summary.json');tracks=load(D/'tracks.json');events=load(D/'replans.json')
    primary=[r for r in rows if r['kind']=='room'];h,=[r for r in rows if r['kind']=='hold']
    assert len(primary)==6 and len(tracks)==7
    runs=[]
    paths=load(D/'plans.json')
    changes={r['name']:r for r in csv.DictReader((D/'plan_changes.csv').open(encoding='utf-8-sig'))}
    for r in rows:
        n=r['name'];t=tracks[n]
        assert (D/n/'navigation.gif').is_file()
        change=changes[n];when=change['first_outer_sec']
        event=float(when) if when and change['first_route']=='center' else None
        if room(r)=='hold':event=next((round(e['plan_time']-t0,1) for e in events if e['name']==n and e['confirmed'] for t0 in [load(D/n/'result.json')['goal_time']]),None)
        runs.append(dict(**t,name=n,plans=paths[n],event=event,room=room(r),seed=r['seed'],title=route(r)+'　·　'+fmt(r,'seconds')+'초　·　'+fmt(r,'path_m',1,2)+' m',
          caption=f"최소 간격 {fmt(r,'gap_m',100)} cm　·　목표 오차 {fmt(r,'error_m',100)} cm"))
    labels='배치|seed|도달·정지|통과 방식|시간 s|거리 m|오차 cm|최소 cm|25 cm|재계획 확인/요청|기록'
    header=f"Navfn + Piecewise ARX 기반 MPPI로 책상 5개와 의자 23개가 있는 방을 주행했다. 세 배치에서 두 번씩 완료한 주행 중 {a['operational_success']}번 도착해 멈췄다."
    routes=' '.join(f"{names[s]}에서 중앙 직접 통과 {sum(r['direct_gate']=='True' for r in primary if room(r)==s)}회, 외곽 우회 {sum(r['route']=='outer_aisle' for r in primary if room(r)==s)}회." for s in SCENARIOS)
    routes+=' 좁은 틈을 선택하지 않았다는 결과만으로 물리적인 통과 가능 여부를 단정할 수는 없다.'
    routes+='<p>아래는 출발 후 전역 경로가 의자 사이 단면(x = 3.3 m)을 어디로 지나는지 추적한 결과다. 외곽 경로는 y가 −2.2 m보다 작은 경우다. 정체에 따른 목표 재전송과 구분한다.</p>'
    routes+=table('배치|seed|최초 계획|처음 외곽으로 계획한 시점|실제 주행',[[names[room(r)],r['seed'],dict(center='중앙',outer='외곽',other='기타')[c['first_route']],(c['first_outer_sec']+'초') if c['first_outer_sec'] else '없음',route(r)] for r in primary for c in [changes[r['name']]]])
    for r in primary:
        c=changes[r['name']]
        hist=json.loads(c['transitions'])
        if len(hist)>2 and hist[-1][1]=='outer':
            routes+=f"<p>{names[room(r)]} seed {r['seed']}에서는 {hist[1][0]:.1f}~{hist[-1][0]:.1f}초 사이 전역 경로가 중앙과 외곽 사이에서 {len(hist)-1}번 바뀐 뒤 외곽으로 정해졌다. 이 횟수는 몸통이 방향을 바꾼 횟수와 별개다.</p>"
    closest=min(primary,key=lambda v:float(v['gap_m']))
    near=tracks[closest['name']]['nearest']
    routes+=f"<p>가장 가까웠던 순간은 {names[room(closest)]} seed {closest['seed']}의 {near['t_s']:.2f}초 지점이다. {near['object']}까지 남은 간격은 {100*near['gap_m']:.1f} cm였다. 위 지도에서 해당 배치와 seed를 고른 뒤 ‘최소 간격 보기’를 누르면 확인할 수 있다.</p>"
    msg=f"일반 주행에서 정체로 인한 재계획 요청은 {a['replans']}회, 새 경로 확인은 {a['confirmed']}회였다. "
    motion={r['name']:r for r in csv.DictReader((D/'motion.csv').open(encoding='utf-8-sig'))}
    assert len(motion)==7
    primary_motion=[motion[r['name']] for r in primary]
    stops=[]
    for r in primary:
        n=r['name'];m=motion[n]
        trace=list(csv.DictReader((D/n/'trace.csv').open(encoding='utf-8-sig')))
        first=next((v for v in trace if v['sync_kind']=='fresh' and float(v['sync_status'])==1),None)
        stops.append([names[room(r)],r['seed'],fmt(first,'goal_distance',100) if first else '없음',fmt(trace[-1],'goal_distance',100),fmt(r,'error_m',100),fmt(r,'stop_drift_m',100),m['goal_stop_steps']])
    stop_table='<details><summary>정지 명령 전후의 목표 오차</summary><p>목표 판정 때 0 명령을 보내도 몸통은 조금 움직일 수 있다. 최대 변위는 영 명령 직전 몸통 위치를 기준으로 측정했다. 정지 예외는 즉시 0으로 바꾸면서 한 축 이상에서 일반 변화율 한도를 넘은 횟수다.</p>'+table('배치|seed|목표 판정 cm|1초 정지 확인 cm|추가 관찰 후 cm|최대 변위 cm|목표 정지 예외',stops)+'</details>'
    held=[e for e in events if e['name']==h['name']]
    t0=load(D/h['name']/'result.json')['goal_time']
    if held:
        r=list(csv.DictReader((D/h['name']/'trace.csv').open(encoding='utf-8-sig')))
        t1=next(float(x['t']) for x in r if x['state']=='aborted' and int(float(x['navigation_error_code']))==105)
        msg+=f"별도 정체 시험은 목표 전송 {t1-t0:.1f}초 뒤 진행 부족(105)을 확인했고 {held[0]['t']-t0:.1f}초에 목표를 다시 보냈다. "
        if held[0]['confirmed']:
            msg+=f"{held[0]['plan_time']-t0:.1f}초에 새 경로를 확인했다. "
        if held[0]['moved_1m']:msg+="이후 몸통이 재계획 지점에서 1 m 이상 이동했다. "
    else:msg+="별도 정체 시험에서 재계획이 발생하지 않았다. "
    msg+=f"별도 시험 도달·정지 판정은 {yn(h,'operational_success')}이다."
    brake=motion[h['name']]
    msg+=f" 강제 정지 45주기 중 {brake['hold_raw_moving_ticks']}주기에서 MPPI의 평면 출력이 0.01 m/s를 넘었다. 이 구간의 몸통 최대 변위는 {fmt(brake,'hold_max_displacement_m',100,2)} cm였다."
    times=table('배치|seed|전진 s|후진 s|횡이동 s|최적화 횟수|중앙값 ms|95백분위 ms|100 ms 초과|경로 수',[[names[room(r)],r['seed'],*[fmt(r,k) for k in ('forward_s','reverse_s','lateral_s')],r['frames'],fmt(r,'median_ms'),fmt(r,'p95_ms'),r['over100'],r['plans']] for r in primary])
    times+=f"<p>후진 명령이 0.01 m/s를 넘은 주행은 6회 중 {sum(float(r['reverse_s'])>0 for r in primary)}회였다. 모든 주행에서 후진 후보는 평가했다. 후방 목표를 강제로 준 시험은 포함하지 않았다.</p>"
    avail=[int(r['first_step_reverse_candidates_at_launch']) for r in primary_motion]
    stop_count=sum(int(r['goal_stop_steps']) for r in primary_motion)
    times+=f"<p>출발 시 바로 후진할 수 있던 후보는 한 번에 {min(avail)}~{max(avail)}개였다. 전진 속도가 올라가면 변화율 제한 때문에 곧바로 후진할 수 없다. 각 3초 계획의 마지막 시점까지는 모든 최적화에서 격자 후보 중 180개가 음의 전후 명령을 냈다.</p>"
    checks=f"일반 주행에서 물리 표본 {a['phys']:,}개와 최적화 {a['frames']:,}회를 확인했다. 사각형 겹침 {a['overlaps']}개, 넘어짐 {a['falls']}개, 충돌 형상 이탈 {a['envelope']}개, 속도 위반 {a['amplitude']}개, 일반 변화율 위반 {a['rate']}개, 정지 변화율 예외 {a['stop_exceptions']}개였다. 정지 예외 중 {stop_count}개는 목표 판정 직후 속도 명령을 0으로 바꾼 경우다. 최종 예측 경로 검사에 따른 정지는 {a['guard_stops']}회였다."
    q=R/'evidence'/'interrupted_9872'
    if q.is_dir():
        header+=" 응답 시간 초과로 중단된 한 번은 같은 설정으로 다시 실행했다."
        log=next((q/'work').glob('*container.log'))
        assert 'Fresh optimizer result timeout for observation 232' in log.read_text(errors='replace')
        times+=f'<div class="call"><b>중단 기록 1건</b>　주통로 차단 seed 9872의 첫 실행에서 관측 232에 대한 응답이 어댑터 대기 한도 8초 안에 도착하지 않아 연결이 종료됐다. 같은 관측의 최적화 기록은 남아 있어 시간 초과의 세부 원인은 확정하지 못했다. 조건을 유지한 재실행을 표에 넣었다. 일반 주행 7번을 시작해 6번을 끝냈으며, 위 도달률의 분모는 완료한 6번이다. <a href="{log.relative_to(R).as_posix()}">중단 로그</a></div>'
    replay=list(csv.DictReader((D/'precision_all.csv').open(encoding='utf-8-sig')))
    assert {v['name']:v['frames'] for v in replay}=={r['name']:r['frames'] for r in rows}
    checks+=f" 후보 재현 과정에서 계산 정밀도 차이가 발견돼 C++ 입력 설정의 수치 정밀도를 반영했다. 7회 전체에서 매 최적화마다 후보 7개를 다시 계산한 결과 최대 절대 차이는 {max(float(v['max_abs_error']) for v in replay):.2g}였다. 자세한 대조 과정은 재현 문서에 있다."
    values=dict(HEAD=header,ARR=a['operational_success'],STRICT=a['strict25'],MIN=f"{a['min_gap']*100:.1f}",OVERLAP=a['overlaps'],
        RUNS=table(labels,[line(r) for r in primary])+stop_table,ROUTES=routes,RECOVERY=msg,RETRY_TABLE=table(labels,[line(h)]),TIMES=times,CHECKS=checks,
        PAYLOAD=json.dumps(dict(geometry={s:layout(s) for s in SCENARIOS},runs=runs),ensure_ascii=False,separators=(',',':'),allow_nan=False))
    html=(R/'room_page.html').read_text(encoding='utf-8-sig')
    for k,v in values.items():
        key='@'+k+'@';assert html.count(key)==1;html=html.replace(key,str(v))
    assert not re.search('@[A-Z_]+@',html)
    (R/'report.html').write_text(html,encoding='utf8')
    print(header,routes,msg,checks,sep='\n')
if __name__=='__main__':render()
