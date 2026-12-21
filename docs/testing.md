# 공개본 검증 안내

[저장소 첫 화면](../README.md) · [실험 목록](../projects/isaac_go2_deepc/README.md)

## 1. 저장된 표본으로 검사하기

검증에 사용한 환경은 Windows, Python 3.13.7, NumPy 2.5.3이다. 원하는 위치에 복제한 뒤 저장소 루트에서 실행한다. 아래 예시는 별도 가상 환경을 사용한다.

```sh
git clone https://github.com/seorihyeon/Go2_IsaacSim.git
cd Go2_IsaacSim
python -m venv .venv
```

PowerShell에서는 다음 두 명령을 실행한다.

```powershell
.\.venv\Scripts\python.exe -m pip install numpy==2.5.3
.\.venv\Scripts\python.exe run_tests.py
```

Linux나 macOS의 가상 환경에서는 실행 파일 경로가 다르다.

```sh
.venv/bin/python -m pip install numpy==2.5.3
.venv/bin/python run_tests.py
```

[검사 실행기](../run_tests.py)는 같은 이름의 모듈이 섞이지 않도록 버전별로 새 Python 프로세스를 시작한다. 14개 실험 폴더에서 단위 테스트 68개와 내비게이션 검사 3개를 실행한다. 모두 통과하면 마지막 줄에 `All 14 experiment suites passed.`가 나온다.

## 2. 원하는 실험만 확인하기

이미 NumPy가 설치된 환경에서 아래 명령 중 하나를 고른다. 가상 환경을 활성화하지 않았다면 `python` 자리에 위에서 사용한 실행 파일 경로를 넣는다.

| 확인할 내용 | 실행 명령 |
| --- | --- |
| 관측 잡음과 각도 경계 | `python projects/isaac_go2_deepc/navigation_room_noise_v19/test_observations.py` |
| 재계획 조건과 장애물 간격 | `python projects/isaac_go2_deepc/navigation_room_noise_v19/test_room.py` |
| 접촉 모델과 입력 제약 | `python -m unittest discover -s projects/isaac_go2_deepc/contact_mpc_v28 -v` |
| 5단 계단 판정과 단일 턱 비교 | `python -m unittest discover -s projects/isaac_go2_deepc/stairs_v36 -v` |
| 속도 입력과 이전 제어기 비교 | `python -m unittest discover -s projects/isaac_go2_deepc/speed_sweep_v38 -v` |

예를 들어 [v38 회귀 시험](../projects/isaac_go2_deepc/speed_sweep_v38/test_speeds.py)은 [v37에서 추린 네 주행](../projects/isaac_go2_deepc/preview_pose_v37/main/)을 읽는다. 0.5 m/s에서 두 제어기의 발 목표, 토크, 관절 기준각과 자세 계획을 6,335개 시점에 걸쳐 대조한다. 각 실험 폴더의 `main`과 `raw`에는 이처럼 검사에 필요한 표본만 들어 있다.

## 3. 원래 실험을 다시 실행할 때

| 작업 | 공개본의 범위 |
| --- | --- |
| 집계 확인 | CSV와 JSON 결과표, 시행별 기록, 분석 코드로 비교 기준과 수치를 확인할 수 있다. |
| 표본 재생과 단위 검사 | [v22 물리 설정](../projects/isaac_go2_deepc/unitree_v22/physics.json), 제어 모델과 선별한 NPZ를 포함한다. |
| 새 주행 수집 | 원래 환경은 Isaac Sim 6.2.0, CPU PhysX, Windows였다. Nav2 실험은 Docker와 ROS 2 Jazzy도 썼다. [환경 설정](../env.cmd)과 실험별 설치 경로, 필요한 정책 및 이미지 버전을 먼저 확인한다. |
| 원본 전체 재채점과 보고서 생성 | 전체 물리 기록, 렌더링 영상, HTML 보고서, 일부 로컬 컨테이너와 중간 산출물은 공개본에 없다. 기존 실험 문서의 재생성 절차는 당시 환경과 전체 원본을 전제로 한다. |

당시 기록의 해시값은 실험 시점의 파일을 식별한다. 공개본에서는 경로와 설명 문구를 정리했으므로 원본 파일과 바이트 단위로 비교하는 감사 절차에는 당시 파일이 필요하다. 오프라인 검사는 전체 주행이나 원본 해시 검사를 대신하지 않는다.
