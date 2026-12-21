# 실내 주행과 장애물 회피 · v1~v19

[전체 실험](../projects/isaac_go2_deepc/README.md) · [다음 주제 — 평지 보행과 단일 턱](gait.md)

## 방을 우회하는 것과 좁은 틈을 통과하는 것

가구가 있는 방에서 목적지에 가는 경로는 여러 개다. [v5](../projects/isaac_go2_deepc/navigation_mppi_v5/README_ko.txt)에서 방 전체를 주행시키자 기존 방식은 6회 중 2회, Navfn과 MPPI를 조합한 방식은 6회 모두 도착했다. 의자 사이로 직접 통과하게 하자 두 방식 모두 두 번씩 실패했다. 방 전체의 도착 횟수만 보면 놓치기 쉬운 차이다.

후진 목표에서는 로봇이 예상보다 덜 움직이는 문제가 나타났다. [v9 실패 분석](../projects/isaac_go2_deepc/navigation_reverse_failure_v9/findings_ko.txt)에서는 후보 명령과 몸통의 실제 반응을 비교했다. v14에서는 후보 생성과 가중평균 방식을 고정한 채 몸통의 반응을 예측하는 모델을 바꿨다.

| v14 모델 | 도달·정지 | 최종 25 cm 이내 성공 |
| --- | ---: | ---: |
| ARX | 7/9 | 7/9 |
| Polynomial ARX | 8/9 | 8/9 |
| Piecewise ARX | 9/9 | 7/9 |
| MLP-NARX | 9/9 | 8/9 |

뒤쪽 0.45 m와 0.90 m, 옆쪽 1 m의 세 목표에서 시드 3개씩을 사용했다. [시행별 기록](../projects/isaac_go2_deepc/navigation_arx_comparison_v14/results/trials.csv)과 [실험 조건](../projects/isaac_go2_deepc/navigation_arx_comparison_v14/REPRODUCE_ko.md)에서 모델별로 어떤 목표에서 실패했는지 확인할 수 있다.

## 관측 오차를 더하자 성공 횟수가 늘었을까?

v18과 v19는 같은 Piecewise ARX 모델로 같은 방을 주행했다. 가구 배치 세 가지에 각 두 시드를 사용했다. v19에서 평면 위치에 4 cm, 방향에 ±1°의 편향을 주고 시간에 따라 변하는 오차와 거리 센서 잡음도 더했다.

| 판정 | v18 무잡음 | v19 관측 오차 |
| --- | ---: | ---: |
| 목표 도달 후 정지 | 6/6 | 4/6 |
| 위 조건을 만족하고 최종 오차도 25 cm 이내 | 3/6 | 4/6 |

두 줄의 방향이 다르다. 시드 9872의 주통로 차단 배치에서 최종 오차가 27.0 cm에서 19.6 cm로 줄면서 25 cm 기준을 새로 만족했다. 같은 시드의 나머지 두 배치에서는 정지 후 이동량이 5 cm를 넘거나 몸체가 감시 범위를 벗어나 시험이 중단됐다. 두 주행 모두 무잡음 조건에서도 25 cm 기준은 충족하지 못했다.

별도 강제 정지 시험은 위 분모에서 제외했다. 시드별 차이가 크고 두 종류의 관측 오차를 한꺼번에 바꿨기 때문에 개별 센서의 효과를 분리할 수 없다.

- **데이터** · [조건별 대조](../projects/isaac_go2_deepc/navigation_room_noise_v19/results/paired.csv) · [정지 전후 위치](../projects/isaac_go2_deepc/navigation_room_noise_v19/results/endpoint.csv) · [감시 중단 사유](../projects/isaac_go2_deepc/navigation_room_noise_v19/results/trials.csv)
- **구현** · [가구 배치](../projects/isaac_go2_deepc/navigation_room_noise_v19/layout.py) · [오차 생성](../projects/isaac_go2_deepc/navigation_room_noise_v19/observation_noise.py) · [MPPI 최적화](../projects/isaac_go2_deepc/navigation_room_noise_v19/instrumented/optimizer.cpp) · [성공 판정](../projects/isaac_go2_deepc/navigation_room_noise_v19/report_outcomes.py)
- **검증** · [상세 조건](../projects/isaac_go2_deepc/navigation_room_noise_v19/REPRODUCE_ko.md) · [입력 경계 검사](../projects/isaac_go2_deepc/navigation_room_noise_v19/test_room.py) · [실행 방법](testing.md)
