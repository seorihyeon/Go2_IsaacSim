사진 유사 공간 Go2 내비게이션 · navigation_photo_v3

2026-12-10 사용자 제공 사진을 참고한 추정 배치.
최종6회 실행과 독립 재판정 완료: 기본2/2도착, 의자 인출0/2, 주통로 차단0/2.
기본 도착60.5~60.8초(시뮬레이션 시간). 인출은104/205 중단, 차단은208정지/205중단.
모든200Hz기록에서 대체형상 겹침0/전도기준초과0. 실제 우회 완주는 아직 검증되지 않았습니다.
결과·실제영상은 report.html, 원시기록감사는 results/release_audit.json을 확인하십시오.
기존 navigation_v1 / navigation_office_v2, 차량 연구는 보존합니다.

대상·비교:
추정 방 내부13.8x7.4m, 테이블5개·의자23개, 유리 벽·기둥·앞쪽 입구.
입구 안쪽 (0,2.2)m에서 뒤편 (11.65,-2.75)m까지 위치 목표. 최종 방향 자유.
사진에서 치수를 측정한 모델이나 photogrammetry 복원이 아닙니다.
baseline: 중앙 목 부분1.19m.
pulled_chairs: 양쪽 의자 두 개를 각각15cm 인출해 중앙 목.89m.
blocked_main: 중앙 목에 .8x1.1m 카트형 장애물을 놓고 외곽 우회 여부 확인.
모든 변경은 시작 전 정적 배치. 주행 중 갑자기 의자가 움직이는 실험은 아닙니다.
개발1회 후 설정 동결, 세 조건 각각2회. 반복 번호는 무작위 물리 seed가 아닙니다.
실패도 보존하며 실행 결과별 재튜닝/선별/재시도하지 않습니다.

실제 실행:
C:\isaacsim-6.2.0 native PhysX CPU / 제공 Go2 RL 보행 정책.
물리200Hz, 속도 명령10Hz, Smac Hybrid-A* + RPP. DeePC 미사용.
5cm 격자, 계획 최소회전반경.45m, 보수적1x.64m 평면 대체형상＋.08m패딩.
명령 상한 전진.3m/s, 후진.1m/s, 회전.7rad/s. RPP는 후진 사용 안 함.
정확한 시뮬레이션 pose, 무잡음. 계산 중 물리 대기. 실시간 성능 주장은 하지 않음.
제공 RL 정책은 실제 SPORT펌웨어와 다릅니다. 실물 연결/명령 전송 없음.

센서·가구:
가구 정답 위치는 Nav2에 전달하지 않음. 정적 지도는 방 경계만.
721방향(.5도) x6높이(.12/.16/.32/.46/.62/.75m)의 실제 PhysX raycast_all.
자기 Go2를 제외한 nearest hit을 높이별로 구하고 방향별 min으로 가상2Dscan 투영.
광선 관측은 실제 collider 교차. 독립 ray-AABB 계산은 사후/시작 감사에만 사용.
좌판·등받이·4cm의자다리/5cm탁자다리·상판·낮은가로대 등 물리 부품.
운영상 높이.05~.85m를 keepout으로 다루어 테이블 밑 주행 제외.
이 높이를 실제 Go2 몸통 높이라고 주장하지 않습니다.
유리는 시각 투명도만 적용한 고체 collider＋알려진 방 경계.
실제 L1 유리 감지/투과·반사/노이즈/장착자기가림을 재현하지 않음.
여섯 높이 사이/가는 다리/가려진 물체의 검출을 항상 보장하지 않음.
실물 장소의 통과 폭이나 안전을 보증하는 실험이 아닙니다.

GUI 실행 (보조 콘솔 없이 의도한 Isaac Sim 창만 표시):
D:\IsaacSim\launchers\25_Start_Go2_Photo_Room.vbs: 기본 배치
D:\IsaacSim\launchers\26_Start_Go2_Photo_Pulled_Chairs.vbs: 의자 인출
D:\IsaacSim\launchers\27_Start_Go2_Photo_Detour.vbs: 주통로 차단
D:\IsaacSim\launchers\28_Open_Go2_Photo_Report.vbs: 결과 보고서
Docker Desktop/이미지 isaac-go2-office:v2 필요. 꺼져 있으면 실행기가 Docker 시작.
이 프로젝트 전용 컨테이너 isaac-go2-photo-v3,127.0.0.1:8879,ROS domain75.
실행은 새 results/demo_날짜_시각_조건에 기록 후 닫힙니다. 기존 결과 덮어쓰기 없음.
기존 다른 프로젝트 컨테이너나 Docker 엔진 자체를 종료하지 않습니다.

자료:
photo_reference.png: 사용자 사진 원본 사본, protocol.json에 SHA256.
layout.py: 모든 조건의 추정 치수/시작/목표/센서높이 단일 정의.
protocol.json: 최종 실행 전 동결 해시/공통 조건/성공 기준.
environment.json/sources.json: 실제 환경과 기술 근거.
results/dev1_baseline: 개발 실행. 최종6회와 분리.
results/final1_*,final2_*: 최종 반복 비교. *_sources: 각 실행 직전 소스 사본/해시.
각 폴더 trace.csv(10Hz),physics_trace.csv(200Hz): 실제 pose/명령/자세/시간.
scans.jsonl.gz: 높이별 range/hit ID/투영값/시각/pose. hit_paths.json: ID해석.
scene_geometry.json: author한 가구 부품/치수. 센서 제어기에는 정답으로 주지 않음.
sensor_audit.json: native ray와 독립 ray-AABB 두 빔위상 비교.
leg_visibility.json: 다리별 실제 hit/관측거리/가장 가까운 위치의 가림 여부.
scene.png/navigation.gif: 실제 Isaac 렌더링. scene_snapshot.usda: 장면 참조.
work/*_nav2.log,*_simulator.log: 최종 실행별 원시 로그.
results/final_verification.json: 독립 기하와 도착 원시 기록 판정.
results/verification_negative_controls.json: 손계산2배치＋손상4사례.
results/outcome_diagnosis.json: 최종 위치·마지막 계획·104/205/208 원시 로그 근거.
results/release_audit.json,artifact_manifest.json: 동결/재판정/최종 자료 해시.
parent_manifest.json: 기존v2 원본 소스 보존 해시.
figures/trajectories.png,report.html: 비교 그림/수치/실제 영상/한계.

검증 기준:
Nav2성공＋실제 목표거리.35m이내11표본(1초)＋명령0＋최근1초이동<.05m.
10Hz관측과해당200Hz실제pose 연결, 시각/명령이력/scan 높이·투영값 대조.
실행기SAT감시와 독립 polygon-clipping/거리계산을 모든200Hz표본에서 대조.
대체형상 겹침/전도 기준 초과 없는지 확인. 실제 발별 접촉력 측정은 아님.
실제planner208 경로없음·정지,207계획시간초과,205현재위치점유/그외중단을 구분.
x3.3m 첫 전진 통과 시 중앙y=.2~1.1m / 외곽y<−2.2m를 기록.
모든 반복의 실제 경로와 도착 여부를 기록. 계획선만 보고 우회 성공으로 판정하지 않음.

분석(일반 Python):
python check_verification.py
python analyze.py --label final1
python analyze.py --label final2
python diagnose_outcomes.py
python verify_release.py
보고서(SDK Python, 절대경로 필수):
python.cmd D:\IsaacSim\projects\isaac_go2_deepc\navigation_photo_v3\build_report.py
추가 시험:
python pipeline.py --scenario blocked_main --label 새이름 --gui
benchmark.py는 빈 final1/final2용 6회 실행기입니다. 기존 최종 결과가 있으면 중단합니다.

동일 제어 설정 재사용, 네이티브 관측/실제 위치 확인, 독립 검사기 설계는 별도 검토 통과.
후속 연구를 위한 시뮬레이션 내비게이션 결과이며 DeePC/실물/실시간 검증 결과와 구분합니다.
