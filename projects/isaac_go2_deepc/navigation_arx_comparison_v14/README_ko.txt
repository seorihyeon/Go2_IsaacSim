Go2 몸통 응답 모델 4종과 MPPI 주행 비교  ·  2026-12-12
보고서  D:/IsaacSim/projects/isaac_go2_deepc/navigation_arx_comparison_v14/report.html
새 명령 12개, 주행 seed 9141~9143, 뒤 0.45m·뒤 0.90m·옆 1m 총 36회
모델 | 도달·정지 | 최종 25cm | 몸통 정체 합계 | 3초 위치오차 중앙값 | 정체 재현율 | 단독 예측 중앙값
ARX | 7/9 | 7/9 | 15초 | 8.96cm | 38.8% | 2.69ms
Polynomial ARX | 8/9 | 8/9 | 0초 | 6.39cm | 46.5% | 3.89ms
Piecewise ARX | 9/9 | 7/9 | 0초 | 3.40cm | 62.0% | 2.80ms
MLP-NARX | 9/9 | 8/9 | 0초 | 2.68cm | 59.7% | 61.32ms
네 모델은 동일한 구조화 후보 생성과 가중평균 방식을 사용했다. NVIDIA 시뮬레이션 보행 정책에 한정되며 실물 검증은 포함하지 않는다.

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
