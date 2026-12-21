Go2 Isaac Sim 장애물 회피 내비게이션 · navigation_v1

상태: 2026-12-10 acceptance1 세 조건의 실제 실행·독립 검사 통과. GUI 실행기 출현 조건도 추가 통과.
목표: 정적 장애물 우회 / 주행 중 나타난 장애물 재계획 / 통로 완전 차단 시 정지.
목표 지점 (10,0)m, 최종 방향 제한 없음. Nav2 위치 허용값.25m.
외부 도착 검증: 실제 거리.35m 이내+Nav2 성공11표본(1초), 명령0, 최근1초 실제변위.05m 미만.

프로젝트 원본: D:\IsaacSim\projects\isaac_go2_deepc\navigation_v1
설치본: C:\isaacsim-6.2.0 / 계산·엔진 캐시: C:\IsaacSimCache
보고서: report.html / 고정 설정·SHA256: protocol.json / 환경: environment.json
실물 Go2에 접속하거나 명령을 보내지 않았습니다.

쉽게 실행 (터미널 보조 창 없이 Isaac Sim GUI만 표시):
D:\IsaacSim\launchers\18_Start_Go2_Navigation.vbs: 주행 중 장애물 출현
D:\IsaacSim\launchers\19_Start_Go2_Static_Obstacle.vbs: 정적 장애물
D:\IsaacSim\launchers\20_Start_Go2_Blocked_Passage.vbs: 완전 차단
D:\IsaacSim\launchers\21_Open_Go2_Navigation_Report.vbs: 보고서
처음 로딩을 기다리면 자동 주행하고 결과를 저장한 뒤 닫힙니다.
재실행 결과는 results/demo_날짜_시각_조건에 보존합니다.
실행 실패 시 메시지와 work/demo_*.log 또는 *_error.txt를 확인합니다.
Docker Desktop이 설치되어 있어야 하며, 중지되어 있으면 실행기가 시작합니다.
시험 이미지 isaac-go2-navigation:v1 (정확한 ID는 environment.json)이 필요합니다.
이미지를 다시 만들어야 할 때만 이 프로젝트에서 docker build -t isaac-go2-navigation:v1 .
새 빌드는 다른 패키지 버전일 수 있으므로 최종 결과와 환경을 다시 비교해야 합니다.

기술 구조:
Navfn 전역 경로 계획 A*2Hz -> RPP 경로 추종10Hz -> Go2 제공 RL 보행 정책 -> PhysX 관절/접촉200Hz.
관측: 실제 PhysX closest-hit raycast 361개,12m,10Hz, 수평면 높이.6m.
위치: 정확한 시뮬레이션 평면 위치·방향. AMCL/SLAM과 측정 잡음은 이 단계에 없음.
ROS2 Jazzy/Nav2는 Docker 컨테이너, Isaac Sim은 Windows 원본 설치본에서 실행.
localhost TCP8877 / ROS 도메인73 / 컨테이너 ROS localhost-only로만 연결.
장애물은 정적 지도에 미리 넣지 않고 raycast->LaserScan->costmap으로 관측합니다.
RPP 자체가 주변을 탐색하는 회피기가 아니라 2Hz 전역 재계획이 우회 경로를 만듭니다.
Go2의 실제 SPORT 펌웨어를 시뮬레이터에서 실행하는 것은 아닙니다.
DeePC를 사용하지 않은 기본 내비게이션입니다.

최종 결과와 검증:
results/acceptance1_static, acceptance1_appearing, acceptance1_blocked
각 trace.csv: 실제 pose/속도/상태, 이전 구간 적용 명령 및 다음 명령, 형상 간격.
scans.jsonl: 매10Hz의 물리 광선 관측, *_paths.json: Nav2 경로 원시 좌표·시각.
scene.png/navigation.gif: 실제 Isaac Sim 렌더링. scene_snapshot.usda: 참조가 포함된 장면 스냅샷.
스냅샷만으로 동작 정책이 재실행되지는 않습니다. 주행 재현은 위 GUI 실행기나 pipeline을 사용합니다.
*_sources/: 조건 시작 전 소스 복사와 SHA256 manifest. live 제어 소스의 해시는 protocol.json에 동결.
acceptance1_verification.json: 독립 polygon clipping/선분 거리, 시각·명령·도착·재계획 검사.
verification_negative_controls.json: 겹침·명령 초과·도착상태 오류·잘못된 planner code·우회계획 부재 검출.
기하 지표는 1.0x.64m의 보수적 평면 footprint 표본 검사이며 실제 접촉 힘 측정이 아닙니다.

분석 명령 (일반 Python):
python check_clock.py
python analyze.py --label acceptance1
python check_verification.py
보고서 갱신 (Isaac SDK Python의 Matplotlib/PIL 사용): python.cmd D:\IsaacSim\projects\isaac_go2_deepc\navigation_v1\build_report.py
새 원시 시험: python pipeline.py --scenario all --label 새이름
기존 결과 이름은 덮어쓰지 않습니다. pipeline이 생성한 자기 컨테이너만 종료·제거합니다.
다른 컨테이너나 기존 차량 프로젝트는 종료·변경하지 않습니다.

개발 기록:
smoke: 제공 Go2 정책의 실제 전진과 안정 보행을 우선 확인.
development_clear: BT error_msg 포트가 Nav2 1.3.14에 없어 goal 거절, 실패로 보존.
development2_clear: 지원 error_code_id 포트로 수정 후 직선 도착.
development3_static, development4_appearing/blocked: 첫 기능 성공.
validation_static: 우회는 했으나 목표 방향까지 맞추다 progress fail105. 실패로 보존.
사용자 요청이 위치 목표이므로 최종 yaw 요구만 해제하고 위치/안전 제한은 유지했습니다.
validate-fix-design 스킬에 따라 독립 설계 검토 2회 후 새 acceptance1 결과와 구분했습니다.
최초의10연속표본은 시간 폭.9초이므로11표본으로 고쳐 엄밀한1초 검증을 적용했습니다.
work/design_review.txt: 원인·설계 및 검증 근거. work/조건명_nav2.log, *_simulator.log: 실행 로그.

범위:
평지·넓은 통로에서 출현 후 정지한 상자를 검증합니다. 계속 움직이는 사람 추적은 아닙니다.
물리가 Nav2 응답을 기다리는 동안 정지하므로 시뮬레이션 응답 시간을 실시간 성능으로 해석하면 안 됩니다.
최종 조건별1회 기능 검증이며 새로운 랜덤seed/잡음/지형의 통계적 강인성 검증은 아닙니다.
실제 기체 적용에는 실제 위치추정·센서·단일 명령 소유권·정지 경로를 별도로 연결하고 검증해야 합니다.
Go2의 SLAM/내장 navigation/SDK 모드와 실제 배포 프로세스 확인이 선행되어야 합니다.
