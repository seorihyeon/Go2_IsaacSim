# 후보 prior에 맞춘 교차항 변경 · v11

[실험 목록](../README.md) · [실내 주행](../../../docs/navigation.md) · [공개본 검증 범위](../../../docs/testing.md)

v10 결과와 모델은 보존한다. 응답 학습·후보 생성·5개 critic·제약·SG·예측 guard는 고정하고 점수식만 비교한다. 실물 로봇에는 접근하지 않는다.

## 수학적 범위

v10의450개 지속 primitive(45종×10 반복),1550개 AR Gaussian,하드 투영은 iid Gaussian 분포가 아니다. 투영·원자 질량을 포함한 연속밀도비를 계산하지 않은 채 원형 Gaussian 교차항을 정확한 중요도 보정으로 쓸 수 없다.

새 방식은 현재 bank의 후보 **슬롯** i에 대해 q_i=1/2000을 기준으로 정한다. w_i≥0, sum(w)=1, T=0.1에서

F(w)=sum_i w_i J_i + T sum_i w_i log(w_i/q_i)

를 최소화하면 w_i=q_i exp(-J_i/T)/sum_j q_j exp(-J_j/T)다. J_i는 기존5개 critic의 합이다. q가 uniform이므로 critic-only softmax이며, **동일 bank에서 기존 교차항을 수치적으로 0으로 두는 것과 정확히 같다.** 새로운 비영 γ 밀도 보정이나 원래 연속 MPPI와 같은 목표를 가진 불편 추정량이라고 주장하지 않는다. 원형의 Gaussian 기준분포 대신 현재 유한 bank를 기준으로 목적을 재정의한 것이다. YAML γ=0.015는 원형·옛방식에 유지하며 새 방식에서는 사용하지 않는다. 추가 입력 L2 비용이나 새 가중치는 도입하지 않는다.

45종 primitive 중복의 질량과 후보 투영 결과를 그대로 보존한다. 이는 전역 제어 공간의 uniform prior가 아니다. 다음 관측에서는 bank와 기준도 달라진다. 이 최적성은 후보 **가중치**에 관한 것이며, 입력 평균·SG·투영·guard 뒤 실제 행위의 최적성이나 도달을 보장하지 않는다.

이론 참고: [Williams et al., Information Theoretic Model Predictive Control (2017)](https://arxiv.org/abs/1707.02342), Gaussian 가정·KL 유도·importance sampling 부분. 위 유한 simplex 문제는 이 실험에서 명시한 별도 목적이며 논문이 이 혼합 sampler를 검증했다는 뜻은 아니다.

## 비교군과 고정 조건

- original(raw0/body0): 기존 MPPI＋같은 공통 보호, 기존 γ 교차항.
- identified(raw2/body2): v10 새 후보＋같은 NARX 몸통 모델＋기존 교차항.
- prior(raw3/body2): 바로 위와 같은 후보·NARX·제약, 유한 슬롯 prior의 critic-only 가중치.

registry에는 command(raw1/body1)도 유지해 기존 ID를 바꾸지 않는다. 실제 primary 일정만 위3개를 선택한다. Python은 MODE_IDS를 사용하고 C++은 controller_contract.json에서 생성한 body/score mapping을 읽는다. verifier는 실행의 mode를 기준으로 raw/body/score 정책을 따로 검사한다.

NARX weights, 6×9 실제 물리 history, u/v 의미, offset1의 u1..u29,u29,30단계/3초,2000슬롯,T=.1,5critic와가중치,명령속도·norm·Δu,27collider/3cm pad,목표반경.25,heading자유,progress .15m/12s,120s budget을 유지한다. 기존 도달·정지 판정과 추가 최종≤.25m 여부를 함께 보고한다. 종료/응급 zero 변화율 예외도 별도 포함한다.

교차항을 더하기 전 critic_base를 깊은 복사로 보관한다. 원형·옛방식의 기존 연산 순서를 유지하고, prior만 저장된 critic_base를 정확히 복원한다. legacy_total−gamma로 빼서 복원하지 않는다. 같은 호출의 동일 bank에 legacy/prior 점수를 모두 기록한다.

## 검증·새 seed

개발8650, 본평가8731/8732/8733을 분리한다. 뒤0.45m·0.9m 각3방식×3seed=18회, 옆1m3방식×seed8731=3회, 총21회. 이미지·소스·모델·스케줄을 본 평가 전에 동결한다. 기존 noise seed(8621~3)로 새 성능을 선택하지 않는다. old snapshot은 수기·점수 경계 검사에만 사용한다.

수용검사: raw3이 NN body2를 유지하는지, raw0/2의 기존 비용·가중치가 보존되는지, raw3 총비용이 critic_base와 bit 일치하는지, uniform·(0,ln3)·중복 슬롯 Gibbs fixture,잘못된 매핑/교차항 잔존/기존교차항 제거 mutation,같은 bank 정책 그림자,모든 ACK↔20physics입력↔pose/history/정지tail,전체 이미지 소스 해시.

근거리 정체는 active 1초 비중첩 구간으로 정리한다. 끝난 각 구간의 명령을 만든 ACK는 이전 행이므로 source ACK가 모두fresh0인 구간만 포함한다. 목표 밖(>.25m)이고 슬롯80% 이상에 실제 적용 명령 평면norm≥.03m/s인 구간 중, 목표 거리 감소<.02m인 시간을 progress 정체로 센다. 그중 평균 실제 평면 속도<.01m/s인 시간을 몸통 이동 정체로 따로 센다. 회전·횡이동은 자유이며 뒤쪽 목표 성공을 순수 후진 성공과 혼동하지 않는다. 근거리 안정적 해소 주장은 새 방식3회 모두 기존 도달·정지 및 최종≤.25m를 만족할 때만 한다.

시뮬레이션 물리는 계산 중 정지한다. 원시 후보·그림자 진단을 포함한 계산 시간과 제어 구간을 보고하고 실시간 운용으로 일반화하지 않는다. 새 seed는 optimizer noise 변화이며 물리 환경 랜덤화나 실물 검증이 아니다.
