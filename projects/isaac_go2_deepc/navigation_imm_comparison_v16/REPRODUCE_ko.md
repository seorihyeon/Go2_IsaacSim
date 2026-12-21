# Go2 MPPI v16 재현과 자료 확인

[실험 목록](../README.md) · [실내 주행](../../../docs/navigation.md) · [공개본 검증 범위](../../../docs/testing.md)

[시행별 결과](results/trials.csv)와 [전환 평가](results/event_summary.json)를 공개했다. 원자료를 바꾸지 않으려면 아래 작업은 복제한 형제 폴더에서 진행한다. 프로젝트의 상위 폴더 구조와 v13·v14 결과, D:/IsaacSim/dependencies/analysis_v7을 유지한다.

## 기록에서 재검증

1. python -X utf8 verify_design.py 로 IMM 혼합의 손계산 예제, v14 계수와 설정, v13 학습 원본 해시, 새 명령과 seed를 대조한다.
2. python -X utf8 events.py 와 python -X utf8 event_audit.py 로 개방루프 예측과 위치 차분 기반 독립 판정을 실행한다. 보관본의 data_protocol.json은 원본 절대 경로를 포함한다. 복제본에서도 독립 판정은 원본 경로를 참조한다. 원본이 없는 환경이라면 아래의 새 실행 절차를 따른다.
3. python -X utf8 audit_batch.py --once 는 아직 검증되지 않은 주행만 검사한다. 한 건을 다시 검증할 때는 python -X utf8 verify_v16.py --label test9651_imm_structured_reverse_near_baseline 처럼 전체 이름을 쓴다. 검증에는 work의 live_controller.yaml 기록도 필요하다. v14에서 복사된 verify_v14.py는 이번 검증에 사용하지 않는다.
4. python -X utf8 aggregate.py, python -X utf8 safety_details.py, python -X utf8 runtime_check.py, python -X utf8 supplement.py 순으로 전체를 집계한다. supplement.py의 실제 명령 재생과 에피소드 재표집은 부가 분석이다. 예측 평가의 사전 기준은 data_protocol.json의 rules, 주행 주 지표는 protocol.json의 analysis에 있다.
5. python -X utf8 benchmark.py 는 Docker에서 별도 C++ 단독 예측 시간을 측정한다. 다른 시뮬레이터와 고부하 작업이 끝난 뒤 실행한다. 저장된 시간 파일을 대체하므로 기존 수치 확인만 할 때는 results/paired_time.csv를 참고한다.
6. python -X utf8 report.py 로 보고서를 구성한다. template.html과 README_ko.txt의 해석 문장은 이번 시험 기록에 한정된다. 재시험으로 값이 바뀌면 다시 검토한다. python -X utf8 check_page.py 는 로컬 Edge와 Playwright로 연결과 표, seed 전환을 확인한다.

## 새 실행

Windows, Python 3.13, D:/IsaacSim/env.cmd, Isaac Sim 6.2.0, Docker Desktop의 로컬 ROS 2 Jazzy 기반 이미지 isaac-go2-arx:v14를 사용했다. 실물 로봇과 연결하지 않는다. 시뮬레이터 기동에는 콘솔을 숨기는 run_hidden.py를 쓴다.

1. 새 형제 폴더에 루트 소스·모델·설정과 instrumented, upstream을 복사한다. protocol.json과 결과물은 복사하지 않는다. data, results, evidence, work 및 work/lane0, lane1, lane2 폴더를 만든다. TCP 8914~8916과 ROS 도메인 90~92가 비어 있어야 한다.
2. python -X utf8 fit_imm.py 로 기존 v13 데이터의 학습·검증 분할에서 imm.json과 instrumented/imm_weights.hpp를 생성한다. 보관된 가중치를 그대로 사용할 때는 이 단계가 필요 없다. Piecewise ARX는 ../navigation_arx_comparison_v14/models.py, MLP-NARX는 ../navigation_mixed_response_v13/train_response.py에 해당한다. 두 기준 모델 파일은 v14와 바이트 단위로 같다. v13의 12개 holdout은 새 모델 선택에 쓰지 않는다.
3. python -X utf8 event_plan.py 로 새 폴더의 명령 계획과 경로를 만든 뒤 python -X utf8 run_hidden.py collect_response.py 로 수집한다. 기존 data를 복제했으면 수집을 생략한다. 각 에피소드는 3초 초기 정지 뒤 4.4초씩 7가지 명령을 순차 적용한다. 명령 변화량을 제한해 목표 명령까지 여러 표본이 걸린다. 각 시점의 states, poses는 같은 인덱스의 commands를 한 구간 적용한 끝의 값이다.
4. 같은 C++와 가중치이면 기존 isaac-go2-imm:v16 이미지를 사용한다. 해당 태그가 없고 부모 이미지가 있으면 docker build --pull=false -t isaac-go2-imm:v16 . 로 생성한다. 다른 이미지로 기존 결과를 덮어쓰지 않는다.
5. python -X utf8 -u batch.py 로 소스와 이미지, 시험 순서를 고정하고 세 격리 환경에서 27회 주행한다. python -X utf8 -u audit_batch.py 로 주행을 검증하고 위 기록 확인 절차를 따른다. CPU·GPU 부하, DDS 및 Nav2 콜백 일정은 seed로 고정되지 않는다. 주행 seed는 후보 난수를 바꾸며 보행 정책, 장면, 초기 상태는 고정된다.

## 판독 방법

- 주행의 실제 설정은 각 results/*_sources/effective_nav2.yaml이다. 루트 nav2.yaml은 생성 전 기본 파일이다. 차체 좌표의 +x는 전진, +y는 좌측이고 각속도 단위는 rad/s다.
- 적용된 명령은 trace.csv의 applied_vx, applied_vy, applied_wz다. 같은 행의 command는 다음 구간에 사용할 값이다. 최종 오차와 형상은 200 Hz physics_trace.csv와 link_transforms.npz에서 확인한다.
- 정체 진입·탈출 예측은 명령 seed 46201~46212의 별도 공통 시험이다. 실제 주행의 목표 도달률과 표본을 섞지 않는다. events.csv의 빈 시점은 3초 안에 전환하지 않았음을 뜻한다. event_forecasts.npz의 paths 순서는 events.csv와 같다. 첫 점은 예측 시작 관측이다.
- ARX 모드별 속도는 관측 보정 후 조건부 평균이다. 모드 분석의 mode_only_speed_m_s는 혼합 모델이 가장 느리다고 예측한 1초에 대한 정체 모드 내부 속력이다. 정체 모드에 확률 1을 강제한 독립 주행이 아니다.
- 실제 적용 명령의 사후 재생은 목표 전송부터 3초씩 겹치지 않게 나눈다. 전체 구간에 정상 응답과 25 cm 초과 거리가 유지되고 80% 이상 유효 명령인 경우에만 포함한다. 측정 평균 평면 속력 1 cm/s 미만, 최대 변위 2 cm 미만이면 3초 정체로 표시한다.
- results/*_optimizer의 압축 프레임은 후보 전체, 확률, 비용, 최종 입력과 계산 시간을 보존한다. 운영 환경의 종단 지연은 이 기록에 포함되지 않는다. 별도 단독 측정은 time_predict.cpp와 benchmark.py에서 같은 C++ 예측기로 수행한다.
