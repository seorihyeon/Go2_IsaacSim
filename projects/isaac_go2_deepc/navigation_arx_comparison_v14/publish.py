from pathlib import Path
import json,hashlib,csv
R=Path(__file__).resolve().parent;D=R.parents[2]
assert D==Path('D:/IsaacSim')
summary=json.loads((R/'results/summary.json').read_text())
t=json.loads((R/'results/paired_time.json').read_text())['summary']
v=json.loads((R/'results/predictions.json').read_text())['models']
lines=['Go2 몸통 응답 모델 4종과 MPPI 주행 비교  ·  2026-12-12',
'보고서  '+(R/'report.html').as_posix(),
'새 명령 12개, 주행 seed 9141~9143, 뒤 0.45m·뒤 0.90m·옆 1m 총 36회',
'모델 | 도달·정지 | 최종 25cm | 몸통 정체 합계 | 3초 위치오차 중앙값 | 정체 재현율 | 단독 예측 중앙값']
for n,label in zip(['arx','poly','piece','mlp'],['ARX','Polynomial ARX','Piecewise ARX','MLP-NARX']):
    a=summary[n]['all'];b=v[n]
    lines.append(f"{label} | {a['operational_success']}/9 | {a['strict25']}/9 | {a['body_stall_s']}초 | {b['xy']['30']['median']*100:.2f}cm | {b['stall']['sensitivity']:.1%} | {t[n]['median']:.2f}ms")
lines+=['네 모델은 동일한 구조화 후보 생성과 가중평균 방식을 사용했다. NVIDIA 시뮬레이션 보행 정책에 한정되며 실물 검증은 포함하지 않는다.','']
text='\n'.join(lines)
(R/'README_ko.txt').write_text(text+"""
report.html에서 seed를 바꾸면 목표별 실제 궤적을 볼 수 있다. 상세 결과를 펼치면 해당 시행의 영상과 기록이 열린다.

REPRODUCE_ko.md    환경과 재현 절차
results/trials.csv    36회 주행, 안전 판정과 최적화 시간
results/prediction_windows.csv    새 명령의 시점별 예측 오차와 정체 판정
results/prediction_episodes.csv    명령 에피소드별 편차
results/applied_replay.csv    주행 입력 전체를 네 모델에 공통으로 재생한 결과
results/stall_replay.csv    3초 이상 연속 정체의 실제 이동과 예상 이동
results/paired_time.csv    동일 후보에 대한 순차 시간 측정과 예열 기록
results/envelope_details.json    몸통 기준 충돌 형상의 경계 이탈
evidence/runtime.json    실제 프레임별 설정 대조 집계
evidence/independent.json    예측 독립 재계산 결과
protocol.json    고정 시험 계획과 소스 해시
""",encoding='utf-8')
print(text)
if '--index' in __import__('sys').argv:
    assert (R/'report.html').exists()
    for path in [D/'START_HERE_Go2_Research.txt',R.parent/'README_ko.txt',D/'README_ko.txt']:
        old=path.read_bytes()
        if R.name.encode() in old:continue
        head=text if path!=D/'README_ko.txt' else '\n'.join(lines[:3])
        prefix=head+'\n실행기 43_Open_Go2_ARX_Comparison_Report.vbs\n\n이전 연구 기록\n'
        path.write_bytes(prefix.replace('\n','\r\n').encode()+old)
        assert path.read_bytes().endswith(old)
    launch=D/'launchers/43_Open_Go2_ARX_Comparison_Report.vbs'
    script='Set shell = CreateObject("WScript.Shell")\nshell.Run Chr(34) & "'+str(R/'report.html')+'" & Chr(34), 1, False\n'
    if not launch.exists():launch.write_text(script,encoding='ascii')
    assert launch.read_text(encoding='ascii')==script
