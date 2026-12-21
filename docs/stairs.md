# 연속 계단과 명령 속도 · v36~v38

[평지 보행과 단일 턱](gait.md) · [전체 실험](../projects/isaac_go2_deepc/README.md) · [검증 방법](testing.md)

## 한 번 넘은 뒤에 어디서 막혔을까?

[v36](../projects/isaac_go2_deepc/stairs_v36/README.md)에서는 디딤판 깊이 28 cm인 5단 계단을 썼다. 출발 거리 92·96·100·104·108 cm와 뒷발 착지점을 앞으로 옮기는 보정량 0~6 cm를 1 cm 간격으로 조합했다. 아래 횟수는 네 발 모두가 해당 단 이상에서 각각 20 ms 이상 연속으로 지지한 주행 수다. 네 발의 지지 시점은 서로 달라도 된다.

| 단높이 | 1단 | 2단 | 3단 | 4단 | 5단 | 완주 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 5 cm | 35 | 35 | 35 | 35 | 35 | 35/35 |
| 6 cm | 35 | 35 | 34 | 32 | 30 | 30/35 |
| 7 cm | 35 | 34 | 2 | 2 | 0 | 0/35 |

7 cm에서 2단까지 간 주행은 34회였지만 3단까지 간 경우는 두 번이었다. [v37](../projects/isaac_go2_deepc/preview_pose_v37/README.md)에서 0.2초 뒤의 몸통 자세까지 고려해 계획을 바꿨다. 7 cm에서 15개 주행의 자세 선택이 바뀌었고, 전체 490개 설정에서 완주 판정이 바뀐 경우는 없었다.

## 속도를 낮추면 완주가 늘어날까?

v38은 보행 주기를 0.4초로 고정하고 명령 속도를 바꿨다. 각 칸은 같은 조합을 비교한 결과다. 0.5 m/s는 v37의 490회를 다시 채점했고, 나머지 네 속도에서 1,960회를 새로 실행했다.

| 단높이 | 0.1 m/s | 0.2 m/s | 0.3 m/s | 0.4 m/s | 0.5 m/s |
| --- | ---: | ---: | ---: | ---: | ---: |
| 5 cm | 0/35 | 0/35 | 14/35 | 20/35 | 35/35 |
| 6 cm | 0/35 | 0/35 | 0/35 | 9/35 | 30/35 |
| 7~18 cm 합계 | 0/420 | 0/420 | 0/420 | 0/420 | 0/420 |

0.5 m/s에서 실패한 조합을 감속으로 완주한 경우는 없었다. 다만 5 cm에서 0.4 m/s를 0.3 m/s로 낮추면 실패에서 완주로 바뀐 경우가 7건, 반대가 13건이었다. 속도를 바꾸면 한 주기 동안 전진하도록 명령한 거리와 착지 예측도 함께 바뀐다.

속도별 경계 높이에서 따로 반복한 210쌍은 모두 완주 판정이 같았다. 몸통과 발 궤적이 전부 같은 경우는 42쌍이었다. 각 조합은 독립적으로 추출한 무작위 표본이 아니므로 완주 횟수를 일반적인 성공 확률로 해석하기 어렵다.

- **단별 진행** · [v36 결과표](../projects/isaac_go2_deepc/stairs_v36/by_height.csv) · [v37 자세 계획 비교](../projects/isaac_go2_deepc/preview_pose_v37/by_height.csv)
- **속도 비교** · [높이별 집계](../projects/isaac_go2_deepc/speed_sweep_v38/height.csv) · [시행별 기록](../projects/isaac_go2_deepc/speed_sweep_v38/main.csv) · [기준 속도와 대조](../projects/isaac_go2_deepc/speed_sweep_v38/paired.csv) · [재시험](../projects/isaac_go2_deepc/speed_sweep_v38/repeat.csv)
- **구현** · [속도 입력](../projects/isaac_go2_deepc/speed_sweep_v38/speed_trot.py) · [완주 판정](../projects/isaac_go2_deepc/stairs_v36/judge.py) · [회귀 시험](../projects/isaac_go2_deepc/speed_sweep_v38/test_speeds.py) · [실험 조건](../projects/isaac_go2_deepc/speed_sweep_v38/README.md)

<details>
<summary>v38 재생 화면 미리보기</summary>

![단높이 6 cm, 속도 0.4 m/s의 주행과 전체 실험 결과](../projects/isaac_go2_deepc/speed_sweep_v38/report.png)

</details>
