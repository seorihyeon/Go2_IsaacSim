"""Write local reading guides and verify links. Pass --index for the original D: workspace."""
from pathlib import Path
from room_results import R,D,load,plan,csv,json,sha,check,sys
def main():
    check('final')
    a=load(D/'summary.json');r=list(csv.DictReader((D/'trials.csv').open(encoding='utf-8-sig')))
    room=[x for x in r if x['kind']=='room']
    hold,=[x for x in r if x['kind']=='hold']
    html=R/'report.html'
    assert html.exists() and (R/'evidence/overview.png').is_file()
    shortcut='46_Open_Go2_Room_Piecewise_Report.vbs'
    heading='Go2 의자·책상 회피 주행  ·  Navfn + Piecewise ARX MPPI  ·  2026-12-12'
    title=[heading,'보고서  '+html.as_posix(),
        f"세 배치 × 2 seed  |  도달·정지 {a['operational_success']}/6  |  최종 25 cm 이내 성공 {a['strict25']}/6  |  최소 간격 {a['min_gap']*100:.1f} cm  |  충돌 사각형 겹침 {a['overlaps']} 표본",
        f"일반 주행 정체 재계획 {a['replans']}회  |  별도 4.5초 강제 정지에서 새 경로 확인 {hold['confirmed']}회  |  별도 시험 도달·정지 "+('성공' if hold['operational_success']=='True' else '실패'),
        '실행기  D:/IsaacSim/launchers/'+shortcut]
    lines=title+['','배치  |  seed  |  도달·정지  |  시간 s  |  최종 오차 cm  |  최소 간격 cm  |  경로  |  후진 명령 s']
    for x in r:
        k=x['scenario'] if x['kind']=='room' else 'hold'
        name=dict(baseline='기본 배치',pulled_chairs='의자 인출',blocked_main='주통로 차단',hold='정체 시험')[k]
        route='중앙 직접 통과' if x['direct_gate']=='True' else '외곽 우회' if x['route']=='outer_aisle' else x['route']
        lines.append('  |  '.join([name,x['seed'],'성공' if x['operational_success']=='True' else '실패',f"{float(x['seconds']):.1f}",f"{100*float(x['error_m']):.1f}",f"{100*float(x['gap_m']):.1f}",route,f"{float(x['reverse_s']):.1f}"]))
    lines+=['','일반 주행 집계에 강제 정지 시험은 포함하지 않았다. 후진 전용 우대와 방향 보너스 없이 명령을 선택했다.',
            '기존 시뮬레이션용 전신 충돌 사각형과 Nav2 패딩 3 cm를 유지했다. 실제 기체와 연결하지 않았다.',
            '재현 조건은 REPRODUCE_ko.md, 측정값은 results/trials.csv, 전역 경로 변경은 results/plan_changes.csv를 참고한다.',
            '정체 복구 사건은 results/replans.json, 후진 후보와 정지 정보는 results/motion.csv에 있다.',
            '각 results 하위 주행 폴더에는 수치 기록과 navigation.gif가 있다. *_optimizer 폴더는 압축 원본이다.']
    (R/'README_ko.txt').write_text('\n'.join(lines)+'\n',encoding='utf8')
    print(*title,sep='\n')
    if '--index' in sys.argv:
        base=R.parents[2]
        assert R==Path('D:/IsaacSim/projects/isaac_go2_deepc/navigation_room_piecewise_v18')
        l=base/'launchers'/shortcut
        content=(l.parent/'45_Open_Go2_Mode_Cost_Report.vbs').read_bytes().replace(b'navigation_mode_cost_v17',R.name.encode())
        assert str(html).encode() in content
        if not l.exists():
            with l.open('xb') as f:f.write(content)
        assert l.read_bytes()==content
        for p in [base/'README_ko.txt',base/'START_HERE_Go2_Research.txt',R.parent/'README_ko.txt']:
            old=p.read_bytes()
            prefix=('\r\n'.join(title)+'\r\n\r\n이전 연구 기록\r\n').encode('utf8')
            if old.startswith(prefix):continue
            assert old.startswith('Go2 모드별 비용'.encode('utf8')) and R.name.encode() not in old
            p.write_bytes(prefix+old)
            assert p.read_bytes()==prefix+old
    paths=[f for f in R.iterdir() if f.is_file() and f.name!='delivery_manifest.json']
    paths+=[f for f in (R/'evidence').glob('*.png')]
    paths+=[f for f in D.iterdir() if f.is_file() and f.suffix in ('.csv','.json')]
    for t in plan['trials']:
        paths.extend([D/t['name']/k for k in ('selection_audit.json','trace.csv','physics_trace.csv','result.json','navigation.gif','scene.png')])
    hashes={f.relative_to(R).as_posix():sha(f) for f in paths}
    (R/'delivery_manifest.json').write_text(json.dumps(hashes,indent=2,sort_keys=True),encoding='utf8')
    print('Manifest entries',len(hashes))
if __name__=='__main__':main()
