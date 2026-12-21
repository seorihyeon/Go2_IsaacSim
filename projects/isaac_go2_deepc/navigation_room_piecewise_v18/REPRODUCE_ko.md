# Go2 방 주행 v18

[실험 목록](../README.md) · [실내 주행](../../../docs/navigation.md) · [공개본 검증 범위](../../../docs/testing.md)

[시행별 주행 결과](results/trials.csv) · [최근접 장애물](results/closest.csv) · [경로 변경](results/plan_changes.csv)

시각은 최초 목표 전송 기준 시뮬레이션 시간이다.

## 실험 범위

- 실제 기체와 연결하지 않았다. Windows의 Isaac Sim 6.2.0에서 get_go2_spec()의 평지 보행 정책, CPU PhysX 200 Hz, ROS 2 Jazzy Nav2의 Navfn과 전방향 MPPI를 함께 구동했다. 제어 주기는 시뮬레이션 100 ms이며 각 관측에 한 번만 최적화한다. 제어 계산과 자료 기록을 기다리는 동안 물리가 진행되지 않는다. Nav2 로그의 주기 초과 경고와 별개로 이 시험으로 실시간 제어 성능을 보장할 수 없다.
- 기존 navigation_mppi_v5/layout.py의 배치와 대조했다. 사진을 토대로 크기를 추정한 방이다. 시작 위치 (0, 2.2) m, 단일 목표 (11.65, −2.75) m, 최종 방위 자유다. 전역 정적 지도에는 방 경계만 있다. 장애물 정보는 6개 높이의 모의 광선으로 얻는다. 시뮬레이터 위치와 자세를 사용하므로 유리 반사나 실제 SLAM 오차를 평가하지 않았다.
- seed 9871·9872는 각기 세 배치에서 같은 MPPI 초기 후보를 쓰며 물리 특성은 고정한다. ROS 메시지 도착 시간은 달라질 수 있다. seed 9873은 정체 복구를 위한 독립 시험이다. 결과에 맞춰 제어기나 실험 배치를 변경하지 않았다.
- 후보 수, 한계, 선택 방식은 controller_contract.json과 각 *_sources/effective_nav2.yaml에서 확인할 수 있다. configuration.py의 공통 템플릿에 최종 한계를 반영한다. Nav2 최종 목표 허용 반경 25 cm와 평가용 도달·정지 판정은 별도다.

## 제어기

1. pipeline.py가 기존 C++ 플러그인과 모델을 고정해 사용한다. 실행 이름의 piece는 Piecewise ARX, refit은 후보 생성과 비용 설정을 고르는 내부 키다. v17의 계수와 C++ 제어기를 재사용했으며 새 학습은 없었다. 실행 모델 번호 2와 적용 설정은 verify_v18.py와 motion_check.py가 확인한다.
2. 매 0.1초에 직전 6개 몸통 관측(전후·횡·회전 속도, 롤, 피치, 높이)과 실제 적용 명령, 다음 후보 명령을 사용한다. 전후 명령이 −0.01 m/s 이상이면 공통식 하나를 쓴다. 그보다 작을 때 회전 절댓값 0.45 rad/s 이상, 횡속도 절댓값 0.05 m/s 이상, 후진 0.14 m/s 이상, 그 외 순서로 네 개 후진 식 중 하나를 적용한다. 각 후보에서 이 선택을 반복한다. 구현 대조 식은 response_numpy.py의 region과 infer에 있다.
3. instrumented/command_core.hpp에서 격자 45개 조합을 각각 10회 배정한다. 전후 목표는 −0.15, −0.075, 0, 0.15, 0.30 m/s다. 횡은 −0.20, 0, 0.20 m/s이고 회전은 −0.70, 0, 0.70 rad/s다. 나머지 1,550개는 이전 계획 주변에서 생성한다. 전후 개수는 대칭이지만 최대 속도와 전체 후보 분포는 대칭이 아니다. 처음부터 후진할 수 있는 후보 수와 3초 뒤 후진 후보 수를 구분한다.
4. 뒤쪽 목표용 후보 편향 및 후진 우대 비용을 사용하지 않는다. 제약·장애물·목표·경로 정렬·경로 추종 비용 합에 온도 0.1로 가중치를 준다. 기존 γ 교차항은 비교 기록에만 남긴다. 가중평균, 평활화, 적용 입력 기준 변화율 제한, 최종 예측 경로 검사를 거친다.
5. navigate.xml의 정기적 계획은 RateController 2 Hz 설정이다. 별도 정체 복구는 기준점에서 4초 내 12 cm 넘게 이동하지 못해 Nav2가 코드 105로 주행을 종료했을 때 작동한다. 5주기 정지하고 현재 위치에서 같은 목표를 다시 요청한다. 최대 두 번까지 허용하며 경로 없음 등 다른 오류에는 적용하지 않는다. 장애물 지도는 보존한다. 누적 경로 길이나 목표까지 남은 거리 감소를 기준으로 삼지 않으므로 제자리 주변을 크게 맴돌면 감지하지 못할 수 있다.
6. 별도 시험은 목표 전송 시각부터 45주기 동안 보행 정책에 보내는 명령만 0으로 고정한다. 원래 출력(raw), 전송 명령(command), 실제 적용 명령(applied)을 분리한다. 새 경로 수신과 이후 1 m 이동, 최종 정지 여부를 따로 검사한다. 일시적으로 구동을 막은 시험 한 번으로 지속적인 막힘이나 탈출 성능을 일반화할 수 없다.

## 판정과 산출물

- results/trials.csv는 주행별 결과다. operational_success는 Nav2 성공, 35 cm 이내의 안정된 종료, 2초 이상 영 명령 유지와 최대 변위 5 cm 이내, 충돌 형상·넘어짐 검사를 종합한다. strict25는 여기에 추가 관찰 후 최종 거리 25 cm 이내를 요구한다. seconds는 최초 목표 전송부터 1초간 정지가 확인될 때까지이며 그 뒤 1.15초의 검사용 관찰은 제외한다. error_m은 이 추가 관찰 이후 값이다.
- results/closest.csv는 200 Hz에서 장애물과 고정 사각형 사이 최소 유클리드 간격이다. tracks.py에서 회전된 네 꼭짓점과 두 사각형 사이의 분리축을 사용해 다시 계산했다. 높이 0.05~0.85 m에 걸친 가구와 벽을 지면에 투영한다. Nav2 패딩 3 cm는 이 수치에 더하지 않는다. 실제 기체의 접촉 센서 값이 아니다.
- 두 의자의 좌판 사이에 로봇 충돌체 27개의 전체 경계가 들어간 채 통로를 완전히 벗어났는지 verify_robot_geometry.py가 판정한다. plan_changes.csv는 단면 x = 3.3 m에서 전역 경로가 처음 외곽(y < −2.2 m)으로 전환된 시각을 기록한다. 첫 계획부터 외곽이면 그 계획을 받은 시각이다. replans.json은 정체에 따른 목표 재전송만 센다.
- motion.csv의 stop_details는 동기화 유형, 상태 코드, 목표 후 시간, 목표 거리, 정지 직전 전후·횡·회전 명령 순서다. fresh 상태 1은 instrumented/controller.cpp의 목표 도달 영 명령이다. 일반 주행 변화율을 넘어선 정지 전환도 제외하지 않고 보고했다. 각 축별 전진·후진·횡이동 시간은 해당 명령 성분 크기 0.01 m/s 초과 기준이며 몸통 속도와 구분한다.
- *_optimizer는 2,000개 전체 후보와 비용·가중치 원본이다. verify_v18.py에서 각 관측의 중복, 전체 입력 제약, 비용 합과 가중치, 선택 명령, 적용 이력을 검사하고 매 프레임 대표 후보 7개의 몸통 예측을 재계산한다. work의 *_live_controller.yaml과 *_nav2.log는 실제 실행 설정과 메시지다. 각 결과 폴더에 보행 영상, 장면, 광선 기록, 물리 로그, selection_audit.json이 있다.

## 다시 확인하기

현재 폴더에서 Windows Python 3.13.7과 D:/IsaacSim/dependencies/analysis_v7을 사용했다. 기존 v5와 v17 폴더는 원본 대조용으로 유지한다. 입력 검증은 Python의 assert를 사용하므로 최적화 옵션을 끈 상태로 실행한다.

~~~powershell
python -X utf8 test_room.py
python -X utf8 precision_all.py
python -X utf8 room_results.py
python -X utf8 tracks.py
python -X utf8 safety_details.py
python -X utf8 plan_audit.py
python -X utf8 motion_check.py
python -X utf8 report.py
python -X utf8 check_page.py
~~~

마지막 단계는 로컬 Playwright와 Edge로 오프라인 화면을 검사한다. 원본 후보를 다시 검사하려면 예를 들어 python -X utf8 precision_audit.py room9871_piece_refit_room_baseline 을 실행한다.

## 물리 실험 다시 실행하기

1. 같은 상위 폴더 아래 새 디렉터리를 만들고 이 폴더의 루트 파일과 instrumented, upstream 디렉터리를 복사한다. 기존 결과와 work는 복사하지 않는다. 새 폴더에 results, data, evidence, work/lane0를 만든다. protocol.json도 유지하면 원래 소스와 Docker 이미지의 해시를 대조한다.
2. D:/IsaacSim/env.cmd가 가리키는 Isaac Sim 설치, 기존 Go2 애셋과 Docker Desktop의 isaac-go2-modecost:v17 이미지를 사용한다. TCP 127.0.0.1 포트 8914와 ROS 도메인 90을 쓴다. 현재 이미지 ID는 protocol.json에 기록되어 있다. Dockerfile로 다시 빌드하면 이미지 ID가 바뀔 수 있다. 이 경우 새 복제본에서만 protocol.json을 제외하고 새 계획을 기록한다.
3. 새 폴더에서 python -X utf8 -u batch.py 로 7회를 순서대로 실행한다. 기존 결과가 있으면 건너뛴다. 완료 후 python -X utf8 -u precision_audit.py --all 를 실행하고 위 집계·검증 절차를 따른다. 원본 압축 후보 파일은 용량이 크다.


## 중단 시도 보존

주통로 차단 seed 9872 최초 실행 도중 어댑터가 232번째 관측의 응답을 8초 안에 받지 못해 시뮬레이터 연결이 끊겼다. evidence/interrupted_9872에 해당 시도의 원본과 로그를 별도로 보존했다. cycle_203.bin.gz는 관측 232에 해당하며 기록된 최적화 구간은 19.37 ms였다. 8초는 어댑터의 전체 대기 한도이며 지연이 생긴 구체적인 원인은 확인되지 않았다. 원래의 protocol.json과 동일한 seed, 설정, 이미지로 해당 주행을 처음부터 다시 실행했다. work/batch.log와 work/resume.log가 각각 첫 실행 묶음과 재개 기록이다. 중단된 시도는 도착이나 장애물 충돌로 분류하지 않았다.

## 후보 생성 산술 대조

초기 verify_v18.py는 설정 파일의 소수 값을 배정밀도로 곱했다. 주통로 차단 seed 9872의 관측 73과 242에서 이 방식이 C++의 단정밀도 변화율 계산과 달라져 후보 재현 오차가 원래 허용치를 넘었다. 최대 차이는 약 0.0000242였다. 제어기에 손대거나 검사 허용치를 늘리지 않았다. precision_audit.py는 기록된 단정밀도 속도·가속도 한계와 모델 간격 곱, 잡음 산술을 사용한다. 제약 원과의 교점은 C++의 근의 공식과 독립적으로 이분법으로 계산했다. 두 관측의 변화율 계산만 일치시켜도 차이가 0.00000004 미만으로 줄었다. 비교는 results/room9872_piece_refit_room_blocked_main_precision.json에 있다. 전체 7회에 같은 대조식을 적용한 precision_all.py는 매 프레임 7개 후보의 30시점 × 3축을 절대 오차 0.0000001 미만으로 확인한다. 실제 적용 명령과 물리 한계 검사는 기존 기준을 유지했다.
