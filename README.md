# Unitree Go2를 이용한 Isaac Sim 주행·보행 실험

가구가 놓인 방에서 목표까지 갈 수 있는지, 단일 턱을 넘을 때 어느 발이 걸리는지, 계단을 오를 때 속도를 낮추면 완주하는 조건이 늘어나는지 살펴본 시뮬레이션 기록이다. 실험 순서대로 v1부터 v38까지 번호를 붙였다.

## 5단 계단을 천천히 오르면 더 잘 올라갈까?

디딤판 깊이를 28 cm, 보행 주기를 0.4초로 고정하고 명령 속도를 바꿨다. 단높이 6 cm에서는 0.5 m/s로 35개 설정 중 30개가 완주했고, 0.4 m/s로 줄이면 9개가 완주했다. 0.5 m/s에서 실패한 설정 중 감속으로 완주한 경우는 없었다.

| 단높이 | 0.1 m/s | 0.2 m/s | 0.3 m/s | 0.4 m/s | 0.5 m/s |
| --- | ---: | ---: | ---: | ---: | ---: |
| 5 cm | 0/35 | 0/35 | 14/35 | 20/35 | 35/35 |
| 6 cm | 0/35 | 0/35 | 0/35 | 9/35 | 30/35 |
| 7~18 cm 합계 | 0/420 | 0/420 | 0/420 | 0/420 | 0/420 |

각 높이에서 출발 거리 5개와 뒷발 착지 보정량 7개를 조합했다. 0.5 m/s 열은 v37의 490회를 다시 채점했고 나머지 네 속도에서 1,960회를 새로 실행했다. 별도로 반복한 210쌍의 완주 판정은 모두 같았고 전체 궤적이 일치한 경우는 42쌍이었다. 표의 비율은 이 설정에서의 완주 횟수를 나타낸다. 실물 Go2의 등반 한계나 성공 확률은 이 실험으로 알 수 없다.

[시험 조건과 판정 기준](projects/isaac_go2_deepc/speed_sweep_v38/README.md) · [높이별 집계](projects/isaac_go2_deepc/speed_sweep_v38/height.csv) · [같은 설정끼리 비교](projects/isaac_go2_deepc/speed_sweep_v38/paired.csv)

![시뮬레이션 기록을 재생한 화면. 0.4 m/s로 단높이 6 cm인 계단에 접근하는 모습과 속도별 완주 횟수](projects/isaac_go2_deepc/speed_sweep_v38/report.png)

## 실험 찾아보기

| 버전 | 질문 | 자료 |
| --- | --- | --- |
| v1~v19 | 목표가 뒤에 있거나 관측에 오차가 생기면 Nav2와 MPPI의 주행이 어떻게 달라질까? | [몸통 응답 모델](projects/isaac_go2_deepc/navigation_arx_comparison_v14/REPRODUCE_ko.md) · [센서 오차 실험](projects/isaac_go2_deepc/navigation_room_noise_v19/REPRODUCE_ko.md) · [대응 결과표](projects/isaac_go2_deepc/navigation_room_noise_v19/results/paired.csv) |
| v20~v26 | 평지에서 이동할 때 발을 얼마나 들고, 턱을 넘을 때 스윙 궤적은 어떤 영향을 줄까? | [기본 정책](projects/isaac_go2_deepc/step_v20/report.md) · [Unitree 공개 정책](projects/isaac_go2_deepc/unitree_v22/README.md) · [스윙 궤적](projects/isaac_go2_deepc/classical_swing_v26/README.md) |
| v27~v30 | 발별 입력과 접촉 반응을 예측해 보행을 보정할 수 있을까? | [시스템 식별](projects/isaac_go2_deepc/foot_id_v27/README.md) · [ARX-MPC](projects/isaac_go2_deepc/response_mpc_v30/README.md) |
| v31~v35 | 뒷발이 턱을 넘는 순간 착지 위치와 몸통 자세를 어떻게 정할까? | [모서리 통과](projects/isaac_go2_deepc/clearance_fsm_v33/README.md) · [하중 배분](projects/isaac_go2_deepc/hind_load_v35/README.md) |
| v36~v38 | 한 번 넘은 턱을 연속으로도 넘을 수 있을까? | [5단 계단](projects/isaac_go2_deepc/stairs_v36/README.md) · [두 시점 자세 계획](projects/isaac_go2_deepc/preview_pose_v37/README.md) · [속도별 비교](projects/isaac_go2_deepc/speed_sweep_v38/README.md) |

## Isaac Sim 없이 확인하기

저장소 루트에서 Python 3.13과 NumPy를 사용한다. 아래 명령은 저장된 시뮬레이션 표본으로 보행 명령, 착지 예측, v37과의 회귀를 검사한다.

```powershell
python -m unittest discover -s projects/isaac_go2_deepc/speed_sweep_v38 -v
python projects/isaac_go2_deepc/navigation_room_noise_v19/test_observations.py
```

## 재현 범위

- 원래 실험 환경은 Windows, Isaac Sim 6.2.0, CPU PhysX였다. 내비게이션에는 Docker와 ROS 2 Jazzy 기반 Nav2도 사용했다. 일부 실행 파일은 `D:\IsaacSim`과 로컬 의존성 경로를 가정한다. 다른 환경에서는 실행 전에 경로와 각 버전의 의존성을 확인해야 한다.
- 이 저장소에는 시뮬레이션 코드, 설정, 분석표, 모델 계수와 회귀 시험용 표본을 담았다. [work](work/)에는 초기 보행 실험과 센서 데이터 수집용 스크립트가 있다.
- 각 실험 문서는 당시 작업 디렉터리를 기준으로 작성했다. 전체 주행 원본, 사진, 렌더링 영상, 생성된 HTML 보고서, 외부 정책 파일, 로컬 컨테이너 이미지는 포함하지 않았다. 이들 파일을 가리키는 링크와 원본 전체를 요구하는 재분석 절차는 별도 자료가 필요하다.
- Nav2 MPPI의 원본은 각 버전의 `upstream`에, 계측과 제어 변경을 적용한 파일은 `instrumented`에 있다. 해당 코드의 저작권 표시와 [Apache License 2.0](third_party/nav2/Apache-2.0.txt)을 보존했다. v22에서 사용한 외부 정책의 출처는 [해당 실험 문서](projects/isaac_go2_deepc/unitree_v22/README.md)에 기록했다.
