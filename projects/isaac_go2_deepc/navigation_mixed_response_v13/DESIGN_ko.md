# 혼합 명령 응답 모델·후보 개선 v13

[실험 목록](../README.md) · [실내 주행](../../../docs/navigation.md) · [공개본 검증 범위](../../../docs/testing.md)

2026-12-12. v10/v11/v12 원본을 보존하며 실물 Go2에는 접속하지 않는다. NVIDIA 제공 Isaac Sim Go2 flat-terrain 정책은 변경하지 않는다.

## 문제와 변경

v12 직접 시험에서 후진·횡이동·회전 혼합 명령은 정책+물리계에서 정체했고, 고정 NARX는 이동을 예측했다. 이에 목표 없는 혼합 hold/switch 데이터로 같은 57-32-32-6 NARX를 재학습한다. 30단계 recursive 상태·위치·yaw 손실과 저이동 창 5배 가중을 사용한다. 분류 임계값과 손실 가중은 data_protocol.json 한 곳에서 관리한다.

기존 목표 없는38episode와 v12의 독립되지 않은 r1 개발17episode만 재사용한다. v12의 r2·내비게이션·재생은 학습에서 제외한다. 새36episode는 train24/validation6/holdout6으로 완전한 에피소드를 분리한다. v10 초기 낙하가 명령 배열에 포함된 수집과, v12의2초 안정화 뒤 배열이라는 차이가 있으며 모든 학습 이력은 배열2.4초 이후다. 물리계는 동일하며 노이즈/실물 일반화 검증이 아니다.

새 sampler는2000슬롯 중1000개를20앵커×5지속시간×10중복으로 구성하고 나머지1000개는 기존 AR Gaussian으로 둔다. hold step은[6,12,18,24,29], 뒤에는zero를 목표로 같은 변화율 제한을 적용한다. 슬롯의 첫 행은 실제 직전 입력이며 실행은offset1이다.20앵커는 command_core.hpp에 고정한다. 구조화된 제안 앵커이며 **20개 모두의 실제 이동을 실증 보장한 집합은 아니다**. 모든 후보는 같은 입력 caps/norm/slew를 지키고 예측 충돌 guard를 통과해야 한다.

## 비교 다섯 군

|군|모델|후보|출력 선택|
|---|---|---|---|
|original|기존 원형 follower|원형 Gaussian|기존 γ·가중평균·SG|
|prior|v11 고정 NARX|v11 450 primitive+1550 AR|critic-only 평균·SG|
|refit|새 NARX|v11 동일|critic-only 평균·SG|
|structured|새 NARX|새1000 structured+1000 AR|critic-only 평균·SG|
|best|새 NARX|structured와 동일|critic최소 안전 후보 직접 실행·SG 우회|

raw0/1/2/3의 의미는 보존한다. 새raw4/5/6은body2로 유지하고 별도의 model/sampler/selection policy를 JSON에서 생성한다. 모델 정책은 primary·guard에 명시적으로 전달하며 follower shadow는 모델 가중치를 쓰지 않는다. 원형/기존prior는 예전 모델을 유지한다.

best는 MPPI의 가중평균과 다른 샘플링 MPC다. 비용 동률은 작은 index 우선, NaN/Inf는 제외하고, 입력/예측 충돌 제약을 통과하는 최소비용 후보를 사용한다. 실제 빌드의 fast-math 하에서 정수 exponent 검사로 finite를 판정한다. SG를 거치지 않으며 selected bank와 투영 후 입력의 차이는≤2e-6, 실제ACK/물리 입력과도 대조한다. no-valid·criticfail은 공통 강제zero 예외이며 pre-guard plan을 실제 적용 궤적으로 표현하지 않는다.

## 동결할 검증 기준

일반 holdout 오차만으로 판단하지 않는다. mixed_model_validation.json을 주 게이트로 사용하고 model_validation.json의 기존 aggregate gate는 보조 진단이다. 새 holdout의 실제 평균 평면 속력<.01m/s 및 실제 최대 excursion<.02m인 창에서 예측 최대 excursion p90≤.05m, 예측 평균 평면 속력 p90≤.02m/s, 기존 모델 대비 endpoint오차 p90 개선을 요구한다. 실제3초 변위≥.06m·평균 속력>.03m/s인 이동 창에서는 오차p90≤.20m, 기존 대비median악화≤.02m를 요구해 전부0인 모델의 퇴행을 막는다. 값은 data_protocol.json이 단일 기준이다.

holdout은 한 번 확인하며 이후 재튜닝하지 않는다. 실패하면 모델 gate 미통과를 명시하고 폐루프 비교는 탐색 결과로 제한한다. 주 평가 seed8841/8842/8843의 뒤0.45/0.9m에서5군30회,seed8841옆1m5회로 총35회다. 개발seed8850은 별도다. 주 평가 후 모델·후보·선택·가중치 변경은 하지 않는다.

입력 전진.30/후진.15/횡.20m/s,yaw.70rad/s,평면norm.30m/s,축별Δ(.06,.04,.15)/.1초,3초horizon,2000슬롯,5critic·가중치·T,충돌27개·3cm pad,goal/progress/정지 규칙은 유지한다. SG 차이는 best의 선택 변경으로 명시한다. 물리는 계산 중 정지하므로 실시간 검증이 아니다. 계산에는 진단 기록·shadow 비용이 포함된다.

성공은 기존 도달·정지 기준과 최종≤.25m를 별도로 표시한다. 근거리 정체의 안정적 해소는 best3/3이 둘 다 통과할 때만 주장한다. 이는 수학적 안정성 또는 전체 정지 구간25cm유지를 뜻하지 않는다. 정체는 v11의 previous source ACK를 사용하는 완전한 비중첩1초 구간 판정을 그대로 사용한다.

## 검증

기존 원형/prior는 격리된 이전 런타임과 개발seed의 실제 후보·critic·입력·몸통 응답을 대조한다. C++/Torch/NumPy recursive golden, 잘못된offset·모델·후보반복·SG 변형 거부, 모든 주 평가 프레임의 정책ID·비용·후보·선택·실제ACK↔200Hz 물리↔root/발 링크를 검사한다. 모델·이미지·효과적 YAML·수집 데이터와 런타임 해시는 주 평가 전에 동결한다.
