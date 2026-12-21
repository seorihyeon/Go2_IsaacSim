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
    from compare import records
    stats=load(D/'comparison.json');x=stats['ideal'];y=stats['noisy']
    shortcut='47_Open_Go2_Room_Noise_Report.vbs'
    title=['Go2 위치 추정 오차와 거리 센서 잡음 시험  ·  2026-12-12','보고서  '+html.as_posix(),
        f"기존 무잡음 → 관측 오차  |  도달·정지 {x['success']}/6 → {y['success']}/6  |  최종 25 cm 성공 {x['strict25']}/6 → {y['strict25']}/6",
        f"최소 간격 {x['gap_cm']['minimum']:.1f} → {y['gap_cm']['minimum']:.1f} cm  |  양쪽 도착 {x['matched_n']}쌍 평균 최종 오차 {x['final_cm']['mean']:.1f} → {y['final_cm']['mean']:.1f} cm",
        '실행기  D:/IsaacSim/launchers/'+shortcut]
    lines=title+['','고정된 Navfn + Piecewise ARX MPPI, 기존 배치마다 2개 seed, 별도 정체 시험 1회다.',
        '초기 편향 4 cm와 ±1°, 시간 상관 오차, 거리 잡음 표준편차 2 cm와 미검출 2%를 가정했다.',
        '실물 Go2를 사용하지 않았고 오차 분포는 가정한 값이다. 35 cm 도달·정지와 최종 25 cm 성공을 구분했다.',
        '', '배치 | seed | 무잡음 → 오차 최소 간격 cm | 무잡음 → 오차 종료 거리 cm']
    for v in records(D/'paired.csv'):
        k=v['scenario'] if v['kind']=='room' else 'hold'
        name=dict(baseline='기본 배치',pulled_chairs='의자 인출',blocked_main='주통로 차단',hold='정체 시험')[k]
        lines.append(f"{name} | {v['seed']} | {float(v['ideal_gap_cm']):.1f} → {float(v['noisy_gap_cm']):.1f} | {float(v['ideal_final_cm']):.1f} → {float(v['noisy_final_cm']):.1f}")
    lines+=['','결과는 results/paired.csv, 정지 명령 전후는 results/endpoint.csv, 실현 오차는 results/noise.csv에 있다.',
        '과정과 판정은 REPRODUCE_ko.md를 참고한다. 비교 대상은 기존 navigation_room_piecewise_v18 폴더에 있다.']
    (R/'README_ko.txt').write_text('\n'.join(lines)+'\n',encoding='utf8')
    print(*title,sep='\n')
    if '--index' in sys.argv:
        base=R.parents[2]
        assert R==Path('D:/IsaacSim/projects/isaac_go2_deepc/navigation_room_noise_v19')
        l=base/'launchers'/shortcut
        content=(l.parent/'46_Open_Go2_Room_Piecewise_Report.vbs').read_bytes().replace(b'navigation_room_piecewise_v18',R.name.encode())
        assert str(html).encode() in content
        if not l.exists():
            with l.open('xb') as f:f.write(content)
        assert l.read_bytes()==content
        for p in [base/'README_ko.txt',base/'START_HERE_Go2_Research.txt',R.parent/'README_ko.txt']:
            old=p.read_bytes()
            prefix=('\r\n'.join(title)+'\r\n\r\n이전 연구 기록\r\n').encode('utf8')
            if old.startswith(prefix):continue
            assert old.startswith('Go2 의자·책상'.encode('utf8')) and R.name.encode() not in old
            p.write_bytes(prefix+old)
            assert p.read_bytes()==prefix+old
    paths=[f for f in R.iterdir() if f.is_file() and f.name!='delivery_manifest.json']
    paths+=[f for f in (R/'evidence').glob('*.png')]
    paths+=[f for f in D.iterdir() if f.is_file() and f.suffix in ('.csv','.json')]
    for t in plan['trials']:
        paths.extend([D/t['name']/k for k in ('noise_audit.json','selection_audit.json','trace.csv','physics_trace.csv','result.json','navigation.gif','scene.png')])
    hashes={f.relative_to(R).as_posix():sha(f) for f in paths}
    (R/'delivery_manifest.json').write_text(json.dumps(hashes,indent=2,sort_keys=True),encoding='utf8')
    print('Manifest entries',len(hashes))
if __name__=='__main__':main()
