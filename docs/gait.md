# 평지 보행과 단일 턱 · v20~v35

[실내 주행](navigation.md) · [전체 실험](../projects/isaac_go2_deepc/README.md) · [연속 계단](stairs.md)

## 평지에서 몸통이 전진할 때 발은 어떻게 움직였을까?

[v20의 평지 기록](../projects/isaac_go2_deepc/step_v20/report.md)에서 5회 동안 몸통은 1.35~1.51 m 전진했다. 그런데 전진 구간 2,764개 프레임 모두에서 네 발이 바닥에서 1 mm도 떨어지지 않았다. 이 관찰을 계기로 [접촉력과 미끄럼](../projects/isaac_go2_deepc/contact_v21/groups.csv)을 따로 측정하고, [공개 정책과 구동 방식](../projects/isaac_go2_deepc/unitree_v22/README.md)을 바꿔 비교했다.

이후에는 보행 주기와 발이 지면에서 떨어지는 동안의 궤적을 직접 정했다. 같은 제어기에서 한 번이라도 넘은 높이와 **출발 거리 다섯 곳에서 빠짐없이 넘은 연속 구간**이 달랐다.

| 실험 | 바꾼 조건 | 관찰 |
| --- | --- | --- |
| [v24](../projects/isaac_go2_deepc/classical_step_v24/README.md) | 평지 보행기로 턱에 접근 | 1~3 cm를 출발 거리 다섯 곳에서 모두 통과했다. |
| [v25](../projects/isaac_go2_deepc/classical_lift_v25/README.md) | 발 들기 높이 | 12 cm를 들어 올리도록 설정하자 6 cm 턱에서 다섯 곳 모두 통과했다. |
| [v26](../projects/isaac_go2_deepc/classical_swing_v26/README.md) | 발을 먼저 들고 앞으로 이동 | 10 cm에서 5/5였지만 7 cm에서 108 cm 출발 한 건이 막혔다. |

## 발의 반응을 잘 예측하면 더 높은 턱을 넘을까?

[v27의 발별 모델](../projects/isaac_go2_deepc/foot_id_v27/README.md)로 시작해 [v28의 접촉 예측](../projects/isaac_go2_deepc/contact_mpc_v28/README.md)과 [v29의 양·음 보정](../projects/isaac_go2_deepc/paired_response_v29/README.md)을 시험했다. [v30](../projects/isaac_go2_deepc/response_mpc_v30/README.md)에서 측정된 반응을 사용한 제어기만 성공한 조건은 7 cm 턱을 108 cm에서 출발한 한 건이었다. 11~15 cm에서는 양쪽 모두 25회 전부 실패했다. 그중 전도는 기존 9회, 보정 적용 후 15회였다.

## 뒷발이 모서리를 넘는 순간

v31~v33에서는 뒷발이 어디에 언제 착지할지 조절했다. v34에서 지형에 맞춰 몸통 자세를 계획했고, v35에서는 뒷발이 넘어가는 동안 몸통 높이와 수직 하중 배분을 바꿨다.

| 단일 턱 높이 | v34 | v35 |
| --- | ---: | ---: |
| 11 cm | 35/35 | 35/35 |
| 12 cm | 28/35 | 28/35 |
| 13 cm | 28/35 | 28/35 |
| 14 cm | 20/35 | 20/35 |
| 15 cm | 3/35 | 8/35 |
| 16 cm | 0/35 | 0/35 |

15 cm에서 통과한 여덟 건은 104 cm 출발 세 건과 108 cm 출발 다섯 건에 몰렸다. 같은 35개 조합을 한 번 더 실행하자 통과 판정은 모두 같았고, 링크 기록 전체가 일치한 경우는 14쌍이었다. 모든 조합이 성공한 최대 높이는 두 방식 모두 11 cm였다.

[하중 배분 코드](../projects/isaac_go2_deepc/hind_load_v35/balance.py) · [높이별 집계](../projects/isaac_go2_deepc/hind_load_v35/by_height.csv) · [재시험](../projects/isaac_go2_deepc/hind_load_v35/repeat.csv) · [자세와 하중 측정 방법](../projects/isaac_go2_deepc/hind_load_v35/README.md)
