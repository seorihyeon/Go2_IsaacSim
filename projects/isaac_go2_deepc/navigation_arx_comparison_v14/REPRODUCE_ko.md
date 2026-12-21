# Go2 모델 비교 재현 절차

[실험 목록](../README.md) · [실내 주행](../../../docs/navigation.md) · [공개본 검증 범위](../../../docs/testing.md)

## 보관 위치와 환경

- [시행별 결과](results/trials.csv)와 [요약](results/summary.json)을 비교할 수 있다.
- Windows, D:/IsaacSim/env.cmd, C:/isaacsim-6.2.0, Python 3.13, Docker Desktop 및 로컬 이미지 isaac-go2-mixed:v13을 사용했다. Nav2의 원본 계열은 ROS 2 Jazzy다. 측정용 이미지는 isaac-go2-arx:v14다.
- 학습 이력과 데이터의 소유 폴더는 바로 옆 navigation_mixed_response_v13이다. 그 폴더의 data_protocol.json은 v10, v12에서 가져온 데이터도 가리킨다. 이번 수집은 이 폴더의 data_protocol.json과 data 아래에만 있다.
- 실물 ROS와 연결하지 않는다. 가상 로봇은 NVIDIA의 Go2 평지 보행 정책을 그대로 쓴다.

## 기록 확인

원본 보존을 위해 계산 및 실행은 이 폴더를 별도의 형제 폴더로 복사한 뒤 수행한다. 복사본에서 새 명령 파일의 경로를 갱신하려면 python prepare_fresh.py를 실행한다. 기존 data 폴더를 복사한 경우 새 수집은 생략한다. 원래의 학습 데이터 경로는 v13에서 읽는다. 원시 결과를 재분석하는 경우에는 수집·주행을 반복할 필요가 없다.

1. 저장된 예측을 재확인하려면 python predict_eval.py, python audit_quality.py --predict를 사용한다.
2. python audit_batch.py --once는 감사 파일이 없는 시행을 검증한다. 이미 있는 시행도 다시 감사하려면 python verify_v14.py --label test9141_arx_structured_reverse_near_baseline처럼 전체 식별자를 준다. 결과 디렉터리 이름의 structured는 네 모델이 공유하는 MPPI 설정 이름이다. 모델 이름은 seed 다음에 있으며 C++ 프레임에도 arx_model_id로 저장된다.
3. python aggregate.py, python safety_details.py, python stall_replay.py, python secondary.py, python audit_quality.py 순으로 전체 자료를 확인한다. 시간 단독 재측정은 다른 무거운 작업이 없을 때 python benchmark.py를 실행한다. C++ 출력과 NumPy 예측의 수치 차이도 검사한다.
4. report.py는 기존 연구 문구와 표를 묶는다. evidence의 해석 문구는 이번 결과에 대한 문장이므로 재시험 후에는 새 값에 맞게 다시 검토한다.

## 처음부터 새로 실행

새 형제 폴더에는 결과 폴더를 복사하지 않고, 루트의 소스·모델·설정과 instrumented, upstream만 준비한다. protocol.json은 새로 생성하므로 기존 것을 복사하지 않는다. delivery_manifest.json은 이번 납품본의 검증 기록으로 재실행에 필요하지 않다. 빈 data, work, work/lane0, work/lane1, work/lane2, results, evidence 디렉터리를 만든다. 다른 인스턴스가 8914~8916번 포트와 90~92번 ROS 도메인을 사용하지 않을 때 실행한다. 기존 이미지 태그는 보존한다.

1. python prepare_fresh.py 후 python -X utf8 run_hidden.py collect_response.py로 새 12개 명령 응답을 수집한다.
2. python models.py로 v13 학습 파일의 해시와 MLP 가중치를 대조하고 회귀 계수를 구한다. MLP를 처음부터 학습한 소스는 v13/train_response.py다. 여기서는 저장된 체크포인트를 쓴다. v13을 직접 재학습하면 원본이 바뀌므로 그 폴더에서 실행하지 않는다.
3. 다른 결과 폴더와 섞이지 않도록 기존 출력 경로를 비우는 대신 별도 새 경로를 쓴다. 원본과 같은 계수·C++ 소스일 때는 이미 존재하는 로컬 이미지 isaac-go2-arx:v14를 사용한다. 새 환경에서 이미지가 없으면 이 폴더에서 docker build --pull=false -t isaac-go2-arx:v14 . 으로 빌드한다. 부모 이미지가 있어야 한다.
4. python -X utf8 -u batch.py로 계획과 소스 해시를 동결하고 36개 주행을 실행한다. 검증은 python -X utf8 -u audit_batch.py로 수행한다. 완료 여부와 각 시행의 로그를 확인한다. 저장된 결과를 덮어쓰는 재시도는 하지 않는다.
5. 위의 기록 확인 절차를 따른다. 동시 실행된 시뮬레이션 간 시간 편차와 Nav2 콜백 스케줄은 seed만으로 고정되지 않는다.

## 분석 범위

- 학습·검증 기준은 models.py, response_numpy.py, coefficients.json, evidence/fit.json, v13/train_response.py를 참조한다. 모델은 주행 중 갱신되지 않는다.
- protocol.json에 명시된 주된 분석은 새 명령의 예측과 정체 분류, 25cm 기준 도달 및 정지, 실제 주행 기록이다. 24·26cm 민감도, 에피소드 재표집, 주행 입력 재생과 실패 구간 재생은 보조 분석이다.
- results/*_optimizer의 cycle 파일은 각 후보의 상태, 비용, 가중치, 최종 입력과 단조 시각을 담는다. 전체 최적화 시간은 trace.begin부터 finish 직전까지다. 따로 저장한 단독 시간은 time_predict.cpp에서 동일한 C++ predict 함수를 호출한 값이다.
- 계산 시간은 해당 컴퓨터·병렬 부하·컴파일 옵션에 의존한다. 물리는 계산 중 정지해 실제 기체의 통신 지연과 마감 누락을 반영하지 않는다.
