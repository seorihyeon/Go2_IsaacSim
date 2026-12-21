Go2 0.9m 뒤쪽 목표 실패 원인 진단 (v9)
2026-12-11~12 / D:\IsaacSim\projects\isaac_go2_deepc\navigation_reverse_failure_v9

먼저 report.html을 보십시오.
원형 MPPI는 저속 응답을 과대평가한 예측 모델이 핵심이며, 평균/직접 선택은 지속 후진 후보 부족·짧고 혼합된 명령과 상태 의존적 보행 응답이 겹쳤다. 비용 가중치 하나 또는 평균 연산만으로 설명되지 않는다.

검증: 기존 실패9회/2264 optimizer frames; native 명령 개입24개.
동일 상태 prefix link max오차 0.0; 실제 후속재생 max오차 0.0.
원형MPPI 2.9초 예측 접근 .29~.33m 대 실제 .045~.067m.
near-rest414프레임 전부에서 raw 첫적용후보에 -.13 이하 없음(마스크/최종보호 전).
지속후진 유효후보는 정의된 기준에서2264프레임 중1개만 존재.
비용 제거 순위 실험은 offline이며 새 폐루프 성공률로 해석하지 말 것.
native 순수후진/step은 응답 진단이며 대체 내비게이션 제어기 성능으로 해석하지 말 것.

재현
python analyze_existing.py
python cost_counterfactual.py
python check_analysis.py
python check_cost_aggregation.py
python run_probes.py
python run_probes.py --protocol probe_extension.json
python verify_probes.py
python build_report.py
python publish_diagnosis.py
초기 명세는 probe_protocol.json(20개), 추가 이유/명세는 probe_extension.json(4개).
prepare_probes.py/prepare_extension.py는 파일이 없는 새 작업본에서만 사용.
run_probes는 완료기록을 건너뛰며 미완료폴더를 덮어쓰지 않음.

results/*/cost_analysis.json: 비용분해/후진후보 커버리지
results/*/matched_prediction.json: 같은 실제입력의 예측/실제 비교
results/*/cost_ablation.json: 동일후보 비용변경 순위
results/probes/*/physics_trace.csv, link_transforms.npz: 모든native200Hz 물리기록
results/probes/*/verification.json: prefix/재현/geometry/응답 검증
results/analysis_checks.json: 손계산/native모델대조/잘못된시간모델거부
results/cost_aggregation_checks.json: 후보1개도포함하는집계/오류mutation거부
evidence/parent_preservation.json: 기존v8 전체파일 해시보존

기존제어기·물리설정·충돌형상변경없음. 실제Go2 미접속.
정책신경망·actuator·접촉·정지상태의내부기전까지식별한결과가아님.
