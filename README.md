# Unitree Go2 · Isaac Sim 주행과 보행 실험

[전체 실험 38개](projects/isaac_go2_deepc/README.md) · [오프라인 검증](docs/testing.md) · [실험 보조 도구](work/README.md)

**Go2가 15 cm 턱을 넘을 수 있다면, 한 단이 15 cm인 계단도 오를 수 있을까?** Isaac Sim에서 단일 턱과 5단 계단을 나눠 시험했다. 단일 턱에서는 15 cm를 35개 설정 중 8개에서 넘었다. 디딤판 깊이가 28 cm인 5단 계단에서는 6 cm를 30개 설정에서 완주했고, 7 cm부터는 완주한 설정이 없었다.

[연구 과정에서 내린 판단](docs/decisions.md)에는 내가 왜 단일 턱에서 연속 계단으로 시험을 옮겼는지, 그 전에 어떤 가설을 확인했는지 정리했다. 실험을 설계하고 실행하는 과정에서 AI가 맡은 일도 함께 기록했다.

![명령 속도 0.5 m/s로 단높이 5 cm인 계단을 오르는 Go2의 네 시점](docs/stairs.svg)

[위 그림의 주행 기록](projects/isaac_go2_deepc/preview_pose_v37/main/3/up_05_50_096_+00.npz)에서 몸통과 네 다리의 위치를 옆에서 본 모습이다. 점선은 몸통의 이동 경로, 주황색은 수직력이 5 N 이상인 발이다.

## 연구 주제

| 주제 | 확인한 내용 | 결과표 |
| --- | --- | --- |
| [실내 주행과 장애물 회피](docs/navigation.md) | 가구 배치 3종과 시드 2개에서 위치·거리 관측 오차를 더하자 도달 후 정지 기준을 만족한 주행이 6회에서 4회로 줄었다. | [배치별 비교](projects/isaac_go2_deepc/navigation_room_noise_v19/results/paired.csv) |
| [평지 보행과 단일 턱](docs/gait.md) | 뒷발이 턱을 넘을 때 몸통 높이와 하중 배분을 바꾸자 15 cm 턱의 통과 횟수가 3/35에서 8/35로 늘었다. | [높이별 비교](projects/isaac_go2_deepc/hind_load_v35/by_height.csv) |
| [연속 계단과 명령 속도](docs/stairs.md) | 단높이 6 cm에서 명령 속도를 0.5 m/s에서 0.4 m/s로 낮추자 완주 횟수가 30/35에서 9/35로 줄었다. | [속도별 비교](projects/isaac_go2_deepc/speed_sweep_v38/height.csv) |

35개 설정은 출발 거리 5개와 뒷발 착지 보정량 7개를 조합한 것이다. 수치는 해당 시뮬레이터와 제어기에서 관찰한 횟수다. 실물 Go2의 통과 한계나 성공 확률은 추정하지 않았다.

## 빠른 검증

Python 3.13 환경에서 저장소 루트를 열고 실행한다. Isaac Sim이나 GPU 없이 저장된 표본으로 제어 계산과 판정 기준을 검사할 수 있다.

```sh
python -m pip install numpy==2.5.3
python run_tests.py
```

[검증 안내](docs/testing.md)에 개별 실험 실행법, 표본의 범위, 전체 시뮬레이션에 추가로 필요한 자료를 정리했다.

## 출처

- [Nav2 MPPI 원본과 변경 파일](projects/isaac_go2_deepc/navigation_room_noise_v19/)에는 원저작권 표시와 [Apache License 2.0](third_party/nav2/Apache-2.0.txt)이 적용된다.
- [Unitree 공개 정책의 버전과 설정](projects/isaac_go2_deepc/unitree_v22/README.md)을 기록했다. 외부 정책 가중치와 Isaac Sim 자산은 별도로 받아야 한다.
