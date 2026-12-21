# Go2 공개 정책 단일 턱 실험

[실험 목록](../README.md) · [보행과 단일 턱](../../../docs/gait.md) · [공개본 검증 범위](../../../docs/testing.md)

2026-12-15 · Isaac Sim 6.2 · [높이별 결과](summary.csv) · [실행 및 분석 스크립트](../../../work/go2_unitree_v22/)

## 비교 기준

- NVIDIA의 기존 Go2 평지 정책은 [v20 주행](../step_v20/trials.csv) 중 전진 명령 0.5 m/s, 정면 진입인 90건을 다시 채점했다. 힘과 마찰은 [v21 접촉력 기록](../contact_v21/forces.csv)에서 같은 평지 5건을 분석했다.
- Unitree 공개 정책은 [unitree_rl_lab 커밋 746ccdf](https://github.com/unitreerobotics/unitree_rl_lab/tree/746ccdfbd3ece0b5c0c9f4af103d6df28c343a1c/deploy/robots/go2/config/policy/velocity/v0)의 ONNX 두 파일과 배포 설정을 사용했다. [위상 정의](https://github.com/unitreerobotics/unitree_rl_lab/blob/746ccdfbd3ece0b5c0c9f4af103d6df28c343a1c/source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/mdp/observations.py)를 따랐다. 관측은 몸체 각속도, 몸체 좌표계의 중력 방향, 속도 명령, 보행 위상의 사인과 코사인, 기준 대비 관절 각도, 관절 속도, 직전 출력 순이다. 정지 명령에서는 위상 두 값을 0으로 했다.
- 위치 PD는 PhysX의 관절 위치 드라이브를 사용했다. 토크 PD는 [Unitree Go2HV](https://github.com/unitreerobotics/unitree_rl_lab/blob/746ccdfbd3ece0b5c0c9f4af103d6df28c343a1c/source/unitree_rl_lab/unitree_rl_lab/assets/robots/unitree_actuators.py)의 속도별 한계 곡선을 사용했다. 두 방식에서 모두 이득은 25와 0.5, 정책은 50 Hz, 물리 계산은 200 Hz다. 토크 제어는 5ms마다 목표각 오차와 관절 속도로 토크를 다시 계산한다. 물리 모델과 재질은 v20에서 유지했다. 공개 학습 환경의 로봇 USD나 모든 구동기 속성, 무작위화, 지연까지 일치시키지는 않았다.
- 매회 안정화 후 전진을 시작했다. 정지 명령 시점은 몸통이 모서리에서 55cm 전진했을 때 또는 (출발 거리 cm + 55) / 50 + 3초에 도달했을 때다. 기울기 또는 횡이탈로 일찍 종료되기도 한다. 이후 1.5초 중 마지막 0.5초에서 판정한다. 시작 거리는 안정화 전 기준이다. 각 시도는 결정론적 재시작으로 보행 위상과 턱을 만나는 시점이 달라진다.

## 원본과 검증

위치 PD와 토크 PD의 NPZ는 links에 세계 좌표계의 링크별 위치와 xyzw 쿼터니언, stop에 정지 명령 시점, policy에 47개 입력과 12개 출력을 담았다. 평지 기록의 n과 t는 네 발의 수직력 및 마찰력이다. 저장 순서는 FL, FR, RL, RR이다. tau는 직접 지정한 토크라 위치 드라이브의 실제 관절 토크를 나타내지 않는다.

평지의 힘 분석은 전진 명령 후 0.8~2.3초 구간을 사용했다. 구형 발의 가장 낮은 지점에서 선속도에 회전 속도 기여분을 더했다. 수직력 1 N 초과 구간에서 수평 속력을 적분해 접지 중 미끄럼을 추정했다. 몸체 기준 발 움직임은 발 링크 원점의 몸체 좌표계 z에서 95백분위와 5백분위 차이다. 지면 간격은 발 충돌체의 오프셋과 반지름을 적용한 별도 측정값이다.

공개본에는 시뮬레이션 실행, 채점, 접촉 분석과 기하 검증 코드 및 집계표를 수록했다. 원본 NPZ 전체와 별도 보고서 생성 과정은 포함하지 않았다. 시뮬레이션용 run.py와 sensitivity.py는 Isaac Sim의 python.bat과 --no-ros-env를 사용하며 이미 있는 원본은 건너뛴다.

- [위치 PD 시행별 판정](trials.csv) · [토크 PD 시행별 판정](explicit.csv) · [위치 PD 기하 검증](audit.csv) · [토크 PD 기하 검증](../unitree_v22_pd/audit.csv)
- [평지 지표](flat.csv) · [발별 힘과 이동](feet.csv) · [평지 시계열](forces.csv) · [4·5cm 발별 최종 위치](endpoints.csv)

연속 계단, 실물의 순정 Sport 모드와의 동일성, 실물에서의 통과 가능 높이는 검증하지 않았다.
