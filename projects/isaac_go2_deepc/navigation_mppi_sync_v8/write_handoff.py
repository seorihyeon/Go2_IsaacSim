"""Publish local research pointers after verified numerical results exist."""
from pathlib import Path
import json
HERE=Path(__file__).resolve().parent
summary=json.loads((HERE/'results/summary.json').read_text());assert len(summary['trials'])==21
text=f'''Go2 관측 동기화 MPPI와 유효 최저비용 후보 직접 적용 비교 (v8)
2026-12-11 / {HERE}

report.html을 먼저 보십시오. 결과: {summary['statement']}
총 21회 = 뒤 0.45/0.9m × 3방법 × 3seed(8141/8142/8143) + 옆1m × 3방법 × seed8141.
개발 seed8030은 본비교 제외. Isaac Sim 실제 Go2 보행 정책/물리 시뮬레이션이며 실물 Go2는 미접속.

구현
- 새 관측 ID당 2000개 후보를 1회 평가. 같은 ID는 optimizer/history/warm-start를 갱신하지 않음.
- bundle의 pose/thresholded velocity/직전 실제 적용 입력과 같은 ID의 ACK로 다음 물리 구간을 진행.
- A 기존MPPI의 전체후보 평균+SG+공통출력보호.
- B 동일 hard-valid 후보 softmax 평균, SG 없음.
- C B와 동일 후보/비용의 최저비용 원후보 직접 적용, SG 없음.
- raw 후보란 Nav2 원래 motion-model 단계 후 후보이며 추가 투영/재샘플링하지 않았다는 의미.
- 공통 속도/평면크기/실행입력변화율/패딩형상 costmap guard. offset1부터 실제실행 suffix 검사.
- 무적격/충돌거부/critic실패/종료의 즉시0은 변화율 예외가 생길 수 있으며 실제200Hz입력 전체에 집계.

주요 파일
report.html / findings_ko.txt / results/summary.json: 최종 비교와 수치.
protocol.json: 계수, seed 순서, 런타임 해시, 이미지ID 및 계측 수정 이력.
results/paired_closed_loop_comparison.json: 동일 seed/목표 쌍의 최종오차 (종료시간은 같지 않음).
results/seed_noise_audit.json: 같은 seed 첫잡음 일치 및 3seed간 차이 확인.
results/*/selection_audit.json: 독립 후보·가중치·평균·SG·argmin·ACK·200Hz 기하 검증.
results/*/executed_input_audit.json: 실제 입력 전환과 강제정지 tail 포함 변화율·TV.
results/*_optimizer/*.bin.gz: 모든 후보·비용·마스크·3 shadow·history·noise hash.
results/*/trace.csv, physics_trace.csv, scene.png, navigation.gif: 직접 확인할 결과.
results/*_sources/effective_nav2.yaml: 실제 실행에 쓴 공통 Nav2 설정.
quality_review.json, delivery_manifest.json: 최종 검사/파일 해시.

계측 수정
최초 여섯번째 실행에서 FollowPath 새 worker가 thread-local 로그번호를 재사용해121개 후보파일을 잃음.
관측 ACK는 고유했으며 중복제어 문제가 아님. atomic 기록번호와 exclusive file create로 수정.
기존6회 전부 work/measurement_before_trace_fix 에 보존하고 최종통계에서는 전부 제외.
최종21회는 제어수학·비용·제약·seed를 바꾸지 않고 같은 수정 이미지로 다시 측정.

검증 재실행
python verify_v8.py --label eval
python verify_v8.py --label reg
python post_audit.py
python make_report.py
python finalize_report.py
python work/report_scope_notes.py
python release_audit.py
verify_v8는 issued 입력 통계도 쓰므로 반드시 post_audit로 실제 적용+tail 전환 통계를 보완할 것.
batch.py는 이미 검증된 시행을 건너뛰며 미완료 시행을 자동 재시도하지 않음.
새 측정은 pipeline.py의 새 --label 사용(같은 소스·이미지 검사 유지).

범위
정적 방 배치, 참값 위치/무잡음 raycast, Go2 제공 RL 보행정책, 물리200Hz/외부관측10Hz.
물리를 멈추고 계산하므로 실시간10Hz 달성이나 실물SPORT 응답을 증명한 실험이 아님.
계산시간에는 공통shadow/trace복사 포함, gzip쓰기·센서·대기 제외. 선택기 단독성능 비교 아님.
이전v7원본6848개/약12.35GB 해시 확인 보존.
'''
(HERE/'README_ko.txt').write_text(text,encoding='utf-8')
pointer=f'''현재 먼저 읽을 파일: D:/IsaacSim/projects/isaac_go2_deepc/navigation_mppi_sync_v8/README_ko.txt
보고서: 같은폴더 report.html / 실행기38_Open_Go2_Sync_MPPI_Report.vbs.
{summary['statement']}
관측-최적화1:1 동기화 수정. 동일 유효 후보 평균/최저비용 직접선택과 원형MPPI+공통보호 비교21회.
원시후보/물리/검증/계측수정이력 보존. 실제Go2 미접속. 이전v7 보존.

이전 연구 기록:
'''
for path in [HERE.parent/'README_ko.txt',Path(r'D:\IsaacSim\START_HERE_Go2_Research.txt')]:
    current=path.read_text(encoding='utf-8-sig')
    if not current.startswith('현재 먼저 읽을 파일: D:/IsaacSim/projects/isaac_go2_deepc/navigation_mppi_sync_v8/'):
        path.write_text(pointer+current,encoding='utf-8')
launcher=Path(r'D:\IsaacSim\launchers\38_Open_Go2_Sync_MPPI_Report.vbs')
content='Set shell = CreateObject("WScript.Shell")\nshell.Run Chr(34) & "'+str(HERE/'report.html')+'" & Chr(34), 1, False\n'
if launcher.exists():assert launcher.read_text(encoding='utf-8')==content
else:launcher.write_text(content,encoding='utf-8')
print('LOCAL_RESEARCH_POINTERS_AND_REPORT_LAUNCHER_WRITTEN')
