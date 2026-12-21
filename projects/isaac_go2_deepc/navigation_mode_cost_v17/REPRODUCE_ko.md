# Go2 모드별 MPPI 비용 시험 v17

[실험 목록](../README.md) · [실내 주행](../../../docs/navigation.md) · [공개본 검증 범위](../../../docs/testing.md)

## 구현 위치와 비교 기준

- v16의 기존 IMM은 모드별 몸통 속도를 매 단계 확률로 평균했다. v17은 같은 IMM 혼합과 관측 갱신으로 모드마다 얻은 조건부 속도를 같은 출발점에서 별도로 적분한다. instrumented/command_core.hpp의 Tracks와 predict에 해당한다. 명령 후보마다 같은 관측 초기화에서 시작한다.
- instrumented/optimizer.cpp에서 동일한 후보 2,000개의 세 경로에 Nav2 ConstraintCritic, CostCritic, GoalCritic, PathAlignCritic, PathFollowCritic을 각각 적용한다. 각 호출 전에 비용, 경로 진행 위치 캐시, 경로 유효성 캐시와 실패 플래그를 초기화한다. 모드별 비용과 가중치를 곱해 더한 다음 원래 MPPI 소프트맥스를 적용한다. 가중치는 그 후보의 30개 미래 시점 모드 확률을 시간 평균한 값이다. 세 모드 중 하나에서 전체 후보 평가에 실패하면 실패 플래그를 유지한다.
- 세 가지 모드별 대표 경로를 사용한 근사다. 한 경로 내부에서 모드가 임의로 바뀌는 모든 조합을 계산하지 않는다. 비선형인 경로 비용 전체를 모드별로 계산해 결합한다. 위험회피 항을 추가하지 않았다. 결과 명령에 대한 공통 안전 검사는 원래의 평균 속도 경로와 같은 사각형을 사용한다. 모드별 모든 경로가 안전하다는 보장은 없다.
- C++의 arx_model_id는 Piecewise ARX 2, MLP-NARX 3, 기존 IMM 4, 모드별 비용 IMM 5다. 분리형의 predicted_* 및 trajectory_*는 기존 평균 모형과의 대조와 최종 검사에만 쓰는 진단 기록이다. 실제 점수는 mode0_, mode1_, mode2_로 시작하는 필드에 있다. mode별 weight는 명령 후보별 모드 가중치, weights는 비용을 합친 후의 MPPI 후보 가중치다. 각 mode의 sample에는 후보 0~99, 999, 1000, 1999의 30개 속도와 자세가 있다. endpoint, weight, cost, critic_*는 2,000개 전부를 담는다.
- 상위 제어기 비교에 Isaac Sim 6.2.0과 Nav2 Jazzy를 사용했다. 시뮬레이터의 Go2 보행 정책은 네 구성에서 같다. 예측기만 바꾸며 하위 보행 정책 자체를 학습하지 않는다. 관측은 시뮬레이터의 실제 몸통 자세, 구간 속도와 적용 명령 이력이다. 시뮬레이터 기준 위치를 쓰므로 SLAM 오차나 실기 통신 지연은 평가하지 않았다.

## 보관 결과 재검증

원본을 보존하려면 이 폴더를 새로운 형제 폴더로 복제한다. v13, v14, v16과 v13이 참조하는 기존 데이터 디렉터리를 유지한다. Windows Python 3.13과 D:/IsaacSim/dependencies/analysis_v7을 사용했다. 아래 파이썬 파일은 각 폴더를 작업 경로로 두고 python -X utf8 파일명 형식으로 실행한다.

1. verify_design.py가 손계산 IMM 예제, v16 제어기 계수, v14·v16 Nav2 설정, 학습 원본 해시와 새 seed를 확인한다. branch_checks.py는 손계산 비용과 확률 합을 검사한다.
2. events.py와 event_audit.py로 새 명령 시퀀스의 성능을 구하고 위치 차분에서 독립 판정한다. data_protocol.json은 수집 시 절대 경로를 담고 있다. 원본을 복제한 경우 event_audit.py의 기준은 원본이다.
3. audit_batch.py --once는 selection_audit.json이 없는 주행만 검증한다. 각 시행을 다시 확인하려면 verify_v17.py --label test9761_branch_structured_reverse_near_baseline처럼 전체 이름을 사용한다. work의 live_controller.yaml, *_sources의 effective_nav2.yaml과 결과의 *_optimizer, *_sync.json을 보존한다. 실제 설정은 생성된 effective_nav2.yaml이다. 루트 nav2.yaml은 설정 생성용 입력이다.
4. aggregate.py, safety_details.py, runtime_check.py, supplement.py, goal_replay.py, branch_checks.py --paired 순으로 실행한다. prediction과 주행 입력 재생은 사후 진단이며 주행 순위를 정하는 기준은 protocol.json의 최종 25 cm 통과다.
5. 계산 시간을 새로 측정할 때만 benchmark.py를 실행한다. 시뮬레이터 종료 후 로컬 Docker에서 후보 묶음 6개를 순차 재생한다. 각 묶음에서 실행 순서와 역순으로 한 번씩, 매회 예열 1회 후 5회로 측정한다. C++과 NumPy에서 4개 구성의 후보별 궤적과 새 모드별 세 경로 전체를 대조한다.
6. validate_delivery.py는 원측정 시간과 집계를 검증한다. report.py는 template.html과 findings.json에 이번 실험의 해석을 넣어 보고서를 만든다. 다른 데이터로 재실행하면 해석 문장을 새 결과에 맞게 검토한다. check_page.py는 오프라인 Edge와 Playwright로 표, 링크, seed별 그래프 종점을 확인한다. validate_delivery.py --manifest는 보관 파일의 SHA-256 목록까지 만든다.

## 동일 시험을 새 폴더에서 실행

1. 새 형제 폴더에 루트의 모델, 설정, 소스와 instrumented, upstream을 복사한다. protocol.json과 delivery_manifest.json은 복사하지 않는다. data, results, work, evidence, work/lane0, work/lane1, work/lane2 폴더를 준비한다. TCP 8914~8916, ROS 도메인 90~92에 다른 시험이 없는 상태에서 진행한다.
2. event_plan.py를 실행한 뒤 run_hidden.py collect_response.py로 수집한다. 0.1초 동안 적용한 명령이 같은 인덱스의 상태와 자세를 만든다. 개방루프에서는 초기 정지 3초, 명령 7개를 각각 4.4초씩 적용했다. 각 명령 전환은 순간 점프 없이 공통 변화율을 따른다. 기존 data를 복사했다면 수집은 생략한다.
3. 로컬 이미지 isaac-go2-modecost:v17을 그대로 사용한다. 해당 태그가 없으면 부모 이미지 isaac-go2-imm:v16이 있는 상태에서 docker build --pull=false -t isaac-go2-modecost:v17 . 을 실행한다.
4. 메모리가 부족한 환경에서는 한 번에 하나씩 실행한다. 새 폴더에서 python -X utf8 -c "import batch; batch.freeze()" 로 계획을 먼저 고정하고 python -X utf8 -u serial.py 를 실행한다. 원래 batch.py 메인 함수는 3개 환경을 병렬로 기동한다. resume.py는 이번 작업에서 병렬 수를 줄였던 중간 실행기다. 실험을 다시 시작할 때는 serial.py로 충분하다.
5. audit_batch.py를 실행하고 위 검증 순서를 따른다. 이미 완료한 시험은 건너뛴다. 인프라 오류가 난 자료를 부분 주행과 혼동하지 않도록 별도로 보존한다. 이 보관본은 evidence 아래 초기화·렌더링 중단 기록을 남겼다. 목표 미도달, 진행 실패, 외곽 이탈 등 정상적으로 기록된 주행 실패는 결과에 포함한다.

## 해석할 때 주의할 점

- 난수 seed는 MPPI 후보 잡음에 적용된다. 장면, 초기 자세, 보행 정책 및 차량 특성은 바꾸지 않는다. ROS 콜백 일정과 컴퓨터 부하까지 seed로 고정되지 않는다. 통신과 센서, 시뮬레이션 진행 및 파일 압축은 MPPI 계산 시간에 포함하지 않는다.
- 목표 전달 시점부터 1초씩 나눠 몸통 정체를 집계했다. 결과의 body_stall_s와 longest_body_stall_s는 각각 해당 시행의 누적 초와 최장 연속 초다. 3초 사후 재생 구간은 별도다.
- goal_replay.py는 실제 적용된 명령을 두 비용 방식에 똑같이 재생한다. 정체 구간에서 목표 비용 한 항의 예측을 평가한다. 전체 MPPI의 반사실적 결과로 해석하지 않는다. 예상 접근량은 시작 거리에서 다음 30개 표본의 평균 거리를 뺀 값이다. 평균 경로 방식과 모드별 비용 방식 모두 실제 미래 관측을 사용하지 않는다.
- 새 비용식은 전환 확률이나 몸통 응답 모형을 바꾸지 않는다. 개방루프 전환 표는 기존 IMM과 새 구성의 공통 평균 몸통 예측을 한 번 집계한다. 모드별 비용 IMM에 별도 분류기를 추가하지 않았다.
