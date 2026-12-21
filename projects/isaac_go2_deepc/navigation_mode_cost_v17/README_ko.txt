Go2 모드별 비용 IMM + MPPI 비교  ·  2026-12-12
보고서  D:/IsaacSim/projects/isaac_go2_deepc/navigation_mode_cost_v17/report.html
후진 0.45 m·0.90 m, 측방 1 m, 새 seed 9761~9763, 동일 Nav2 제약으로 36회 주행
구성 | 도달·정지 | 최종 25 cm | 정체 합계 | 단독 예측 | MPPI 중앙값
Piecewise ARX | 9/9 | 6/9 | 0초 | 2.58 ms | 7.90 ms
MLP-NARX | 9/9 | 8/9 | 0초 | 61.60 ms | 61.61 ms
기존 IMM | 6/9 | 6/9 | 44초 | 7.68 ms | 11.85 ms
모드별 비용 IMM | 6/9 | 6/9 | 32초 | 8.90 ms | 15.22 ms
두 IMM은 후진 6회 중 같은 3회에서 실패했다. 정체 합계는 44초에서 32초로 줄었지만 두 주행이 더 일찍 중단됐다.
Isaac Sim의 Go2 보행 정책을 사용했으며 실물 EDU와 연결하지 않았다.

보고서의 seed 버튼을 누르면 목표별 거리 변화를 볼 수 있다. 개별 결과를 펼치면 36회 영상, 명령 및 검증 기록으로 연결된다.

REPRODUCE_ko.md              구현과 재현 방법
protocol.json                시험 계획, 이미지, 소스 해시
instrumented/command_core.hpp  후보별 조건부 경로 적분
instrumented/optimizer.cpp     모드별 비용 평가와 결합
mode_paths.py                 NumPy로 구현한 독립 검사
verify_v17.py                 프레임별 명령·물리 검증
results/trials.csv            주행 결과와 시간
results/initial_pairs.csv     첫 후보 묶음의 비용 및 가중치 비교
results/goal_replay.csv       실제 명령으로 목표 비용 재생
results/events.csv            공통 정체 진입·탈출 검증
results/paired_time.csv       동일 후보의 단독 예측 시간
results/startup_comparison.csv 영상 저장 중단 시점과 재실행 비교
evidence/                     독립 검사, 시동·렌더링 중단 기록과 보고서 화면
