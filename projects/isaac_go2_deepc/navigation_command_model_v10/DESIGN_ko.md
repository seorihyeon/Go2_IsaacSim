# 명령 속도와 몸통 속도를 분리한 Go2 MPPI 비교

[실험 목록](../README.md) · [실내 주행](../../../docs/navigation.md) · [공개본 검증 범위](../../../docs/testing.md)

대상은 기존 NVIDIA Go2 policy를 구동하는 Isaac Sim 6.2.0의 동일한 방·의자 배치다. 실물 Go2에는 접근하지 않는다. 목표는 기존 v8과 같은 위치 목표(뒤쪽 0.45/0.9m, 옆쪽 1m), 위치 허용 오차 0.25m이며 최종 방향은 자유다.

## 비교할 변경

1. original: v8의 Gaussian 후보, 가속도 기반 속도 예측, softmax 평균 및 SG를 유지한다. 공통 최종 충돌 guard만 2.9초에서 3초로 마지막 명령을 0.1초 더 유지한다. 보관된 v8 original 973개 snapshot에서는 이 변경으로 guard 판정이 달라지지 않았다. 다른 미래 상황까지 동일하다는 보장은 아니다.
2. command: 명령 u와 실제 몸통 v를 별도 배열로 둔다. 직전 실제 적용 u부터 명령 변화율을 제한한다. 450개 지속 명령 primitive(45개 균형 격자 반복)와 1550개 시간 상관 Gaussian 후보를 사용한다. 예측은 단순 가속도 follower를 유지한다.
3. identified: command와 같은 후보 생성·비용함수·입력 제약을 쓰되, 목표와 무관하게 수집한 데이터로 학습한 몸통 응답 모델로 예측한다. 출력 guard도 그 모델을 사용하므로 2→3 차이는 예측과 guard의 합이다. 동일 후보의 다른 모델 예측·critic 비용과 최종 평균 계획의 guard 그림자 판정을 기록한다.

새 후보는 혼합·상관·투영을 사용한다. gamma=0.015 항과 softmax는 같은 점수식으로 남기지만, 원래 iid Gaussian MPPI의 정확한 중요도 보정이 아니다. 개선형을 원형 MPPI와 이론적으로 동등하다고 주장하지 않는다. 후진 강제·최소 속도 덮어쓰기·실패 시 숨은 재탐색은 없다.

## 인과·좌표 계약

0.1초 구간의 끝 heading에서 변위로 계산한 평균 vx/vy/yaw-rate와 구간 끝 roll/pitch/height를 상태 6개로 쓴다. 다음 위치는 끝 heading으로 변환한 평균 속도의 적분이므로 저장 pose와 직접 대조할 수 있다. history는 완료된 6구간의 (상태6, 실제 적용 명령3) 54개이며 다음 명령3을 합친 57입력이 다음 상태6을 예측한다. 데이터의 states[k], commands[k]는 같은 완료 구간이다. 입력은 반드시 commands[k+1], 정답은 states[k+1]이다.

실행 history는 물리 관측 ID마다 한 번 갱신하고, idle도 포함하며 FollowPath 재시작으로 지우지 않는다. 0.001 deadband 이전의 raw 몸통 속도를 쓴다. 원형 비용·goal checker에 전달하는 기존 threshold 속도는 유지한다. 출력 offset1에 맞춰 미래 30구간은 u1..u29,u29이며 미실행 u0는 실제 직전 명령으로 고정한다. softmax→기존 제약→같은 SG→공통 입력 투영→몸통 예측 충돌 검사 순이다.

## 식별과 독립 검증

goal-free 38 episode(학습24, 검증8, holdout6), 1149.1초, 10Hz 관측/200Hz 물리. 초기 낙하가 history에 들어가지 않도록 history 전체 t≥2초인 창만 사용한다. 57-32tanh-32tanh-6tanh bounded NARX를 1단계 학습 후 1초·3초 재귀 손실로 학습한다. 정규화와 출력 범위는 학습 데이터만 사용하며 모델 선택은 validation 3초 손실로 한다. holdout은 선택에 쓰지 않는다. 재귀 학습·평가에는 teacher forcing을 쓰지 않는다. 상태 손실과 실제 저장 pose 기준 이동·각도 손실을 함께 사용한다.

모델 gate는 holdout 3초 위치 오차 median≤0.10m, p90≤0.20m로 사전 설정한다. 기존 follower보다 나은지는 별도로 비교한다. 겹치는 창의 수를 독립 반복 수로 해석하지 않으며 episode별 수치도 보고한다. Python/C++ 30단계 일치, 실제 저장 pose 차분, 손 계산 fixture 및 의도적 오류 주입으로 검증한다.

holdout을 4→6개로 확장하는 준비 스크립트의 변수 이름 충돌 때문에 처음 protocol은 36개로 남아 1차 학습이 실행됐다. 이를 숨기지 않고 evidence/fit36_coverage_attempt에 보존했다. 훈련·검증 데이터 및 하이퍼파라미터를 그대로 유지한 채 누락 holdout 2개만 추가하고 동일 학습을 다시 실행했다. 배포 response_model.json의 SHA256은 첫 학습과 정확히 같아 추가 holdout에 맞춘 모델 변경은 없다. 38개 원본 궤적과 별도 pose 감사가 최종 기준이다.

## 동일하게 유지하는 조건과 측정 한계

2000후보, 30단계/3초, 제어10Hz, temperature0.10, gamma0.015, 5개 critic과 가중치, 센서·위치 truth, Navfn 경로, 속도/토크에 해당하는 SDK 명령 한계, delta u, 27개 collider, 3cm pad, progress checker 및 timeout을 유지한다. 고장·노이즈·환경 랜덤화는 추가하지 않는다. seed는 optimizer noise만 바꾸므로 물리 파라미터에 대한 일반화 시험이 아니다.

개발 seed8530과 평가 seed8621/8622/8623을 분리한다. 후진 두 목표×3방식×3seed=18회, 옆쪽 목표×3방식×seed8621=3회, 총21회다. 평가 시작 전에 이미지·소스·모델·설정·계획을 동결한다. 파일이나 부분 실행이 남아 있으면 자동 재실행하지 않는다.

물리는 최적화 중 정지한다. 계산 시간은 진단 로그 및 다른 모델의 그림자 평가를 포함한 값이며 실시간 실행 성공을 뜻하지 않는다. primary_generate_ms도 별도 기록하지만 전체 controller deadline 판정과 동일하지 않다. 응급·목표 종료 zero의 변화율 예외도 전체 물리 trace에서 센다. 학습 예측이 좋아져도 실제 도달·안전성이 개선되지 않으면 부정 결과로 보고한다.
