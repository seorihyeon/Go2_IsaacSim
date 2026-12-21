Go2 충돌 형상·패딩 재검증 · navigation_footprint_v4

상태: 2026-12-10 총20회 네이티브 실행과 원시 검증 완료(본Nav2 16＋고정가드진단2＋순간형상진단2).
방 전체는 두 프로필 모두 기본2/2 도착, 의자인출·차단 각각0/2. 정렬 Nav2도 각각0/2.
실제 순간 전신 형상을 사용한 저속 직선 진단은2/2 전신 통과＋정지. 최소 간격 약6.23cm.
순간 진단 겹침·전도·동결범위초과0. 고정 최대형상 진단은2회 모두 조기 정지.
동일 명령 생성기의 공통182관측 pose·적용명령 오차0.0. 두 반복은 결정적 동일 궤적이며 통계적 일반화가 아님.
보고서 report.html, 집계 results/study_summary.json, 각 release_audit.json을 확인하십시오.
정본 위치: D:\IsaacSim\projects\isaac_go2_deepc\navigation_footprint_v4
기존 navigation_photo_v3 / navigation_office_v2 / navigation_v1은 보존.

사용자 요청:
실제 Go2 크기에 맞춘 계획용 충돌 형상과 축소 패딩으로 세 배치 재비교.
의자 사이를 직접 통과하는지 전신 원시 기록으로 별도 확인.
로봇 물리 모델을 작게 만들거나 발의 collider를 제외하지 않습니다.

크기 산정:
Unitree 공식 정지 치수 .70x.31x.40m: https://www.unitree.com/go2/
설치된 모델의 활성 충돌체27개를 가시성/guide 목적과 무관하게 추출.
보행 정책이 정지·전진·좌우 회전·곡선·후진하는 동안200Hz 링크 pose로 범위 측정.
world-XY를 root 기준으로 평행이동하고 inverse yaw만 적용. roll/pitch에 의한 돌출 유지.
공식 정지 최소와 관측 극값을 포함해 cm 단위 바깥 반올림＋각측2cm 모델 여유.
기본 형상 x[-.53,.38],y[-.37,.39]m = .91x.76m. 앞뒤 비대칭을 유지.
초기1cm여유 개발 진단에서 후방 범위를 .23mm 초과한 기록과 이전 파생값도 보존.
최종16회 시작 전에2cm로 동결. 이후 결과를 보고 모양을 늘려 재분류하지 않음.
측정은 현재 제공 RL 정책의 시뮬레이션 이동 범위이며 실물 기체 실측값이 아닙니다.
공식 정지 폭31cm를 곧바로 보행 footprint에 넣으면 발 움직임을 빠뜨립니다.

비교 설정:
legacy: 기존1.00x.64m 대칭 직사각형＋각측.08m 패딩 →1.16x.80m.
measured: 측정.91x.76m 비대칭 직사각형＋각측.03m →.97x.82m.
패딩은 줄었지만 폭이 줄어든 비교는 아닙니다. 길이와 기준점 여유가 주로 달라집니다.
원래 로봇의 USD·질량·관절·충돌체·보행 정책은 동일합니다.
Nav2 기본 YAML은 보존하고 footprint.py에서 양쪽 costmap의 형상/패딩만 생성.
실제 사용한 effective_nav2.yaml은 각 실행 소스 사본 안에 보존합니다.
두 프로필 모두 같은 측정 기반 unpadded 물리 안전 형상으로 평가합니다.

본 비교16회:
room: 기존/측정 프로필 x 기본/의자인출/주통로차단 x2회 =12회.
입구 안쪽(0,2.2)m →뒤편(11.65,-2.75)m. 최종 방향 자유.
가구는 이전v3와 완전히 같은 추정 배치:테이블5·의자23,방13.8x7.4m.
의자2개 각15cm 인출 시 중앙 목폭 .89m,기본1.19m.
gate_aligned: 두 프로필 각2회 =4회. 같은 의자인출 배치.
통로 앞(1.8,.625)m에서+x 방향으로 생성 →출구 뒤(4.8,.625)m.
정렬 진단의 도착을 방 전체 자율 주행 성공으로 세지 않습니다.
반복 순서는 번갈아 실행. 반복 번호는 무작위 물리 seed가 아닙니다.
실패를 선별·덮어쓰기·몰래 재시도하지 않습니다.

별도 물리 진단: 고정 최대형상2회＋순간 전신형상2회:
physical_gate_protocol.json / run_gate_line.py / physical_gate_batch.py.
Nav2를 사용하지 않고 참값 pose 기반 직선 추종 명령을 동일 저수준 Go2 정책에 전달.
속도.12m/s,회전 상한.35rad/s,정렬된 시작. 이 조건은 본 Nav2 비교보다 유리합니다.
모든 collider의 최소world-x>3.75m(의자 끝3.65＋정지여유10cm)일 때0명령.
전용 line_stopping 상태에서1초 정지까지 안전 검사. 가짜Nav2 succeeded 사용 안 함.
실행기 완료 표시는 참고일 뿐이며 passed/not_verified를 별도 원시 검사로 판정.
직접 통과와 정지는 물리적 저속 가능성 근거이며 Nav2 자동 계획 성공 근거가 아닙니다.
속도와 제어 방식도 다르므로 Nav2 실패 원인 하나를 확정하는 대조 실험은 아닙니다.
dynamic_gate_protocol.json / run_gate_line_dynamic.py / dynamic_gate_batch.py는 명령 생성기를 그대로 두고
정지 가드만 매200Hz 현재27개collider 전체를 포함하는 순간 직사각형으로 바꾼 별도2회입니다.
동결 최대형상 guard가 멈춘 때 실제 순간형상에는 약9cm 여유가 있었습니다.
매순간 전신포함·겹침·전도·최악envelope포함·전신출구·정지를 별도 독립 기하로 검증했습니다.
명령 생성기는 같지만 폐루프 가드가 다르며, Nav2성공/실물안전정책/접촉력0 주장이 아닙니다.


관측기 정정:
최초 BBoxCache가 사용한 authored USD extent가22개primitive의실제size/radius/height/axis와달랐습니다.
현 robot_envelope.py는 primitive 속성과 local transform에서 직접 경계를 계산합니다.
본16회 원본 source/raw는 보존. 모든원시200Hz링크pose를 정확기하로 재계산했습니다.
일부외곽관측열은최대약3.39cm달랐지만,정확한전신은전프레임동결안전형상안에있고
calibration극값/계획형상/직접통과판정은동일하므로본16회물리경로를재작성하지않았습니다.
observer_correction.json: historical/current SHA,결함원인,근거해시.
results/primitive_extent_audit.json: calibration＋16회 전 프레임 보정 감사.
results/calibration/collision_geometry_analytic.json: primitive 속성으로 독립 계산한 정확 경계.
본16회의physics_trace.csv body/world경계열과collision_geometry.json은최초관측기기록입니다.
정확한primitive기하판정은보정감사/원시linkposes/analytic기하를참고하십시오.
측정그래프는bounds_schema_reconstructed.csv를사용하며원본bounds.csv도보존합니다.
benchmark.py는당시동결18파일의역사적실행기입니다. 관측기정정후해당guard는현재root와다릅니다.
최신관측기를이용하는추가주행은pipeline.py를사용하십시오. 원본재현소스는각 *_sources에있습니다.

고정된 공통 조건:
C:\isaacsim-6.2.0 native PhysX CPU + 제공 Go2 RL 보행 정책.
물리200Hz,명령10Hz,Smac Hybrid-A*+RPP,5cm격자,최소회전반경.45m.
Nav2 전진명령상한.3m/s,회전.7rad/s. RPP 후진사용안함.
정적 지도에는 방 경계만. 가구 정답 위치는 제어기에 전달하지 않음.
721방향 x6높이(.12/.16/.32/.46/.62/.75m) 실제 PhysX raycast_all.
자기 몸체를 이상적으로 제거한 nearest hit을 높이별 min으로2Dscan 투영.
테이블 아래 주행을 제외하는 운영상 높이 .05~.85m keepout을 유지.
참값평면pose/무잡음/계산중물리대기. 실시간·실물성능주장없음.
유리광학실패/장착센서자기가림/사람이동/실제SPORT펌웨어는 검증하지 않음.
DeePC는 사용하지 않았으며 실물 접속·명령 전송은 하지 않습니다.
전용 컨테이너 isaac-go2-footprint-v4,127.0.0.1:8880,ROS domain76.
기존 이미지 isaac-go2-office:v2 재사용. 환경은 environment.json.

검증:
Nav2 도착은 실제목표거리.35m이내+성공상태11표본(1초)+0명령+이동<.05m.
10Hz pose와200Hz물리표본,시각·명령지연·센서range투영을 대조.
공통 보수적형상 SAT 실행감시와 독립 polygon-clipping/Euclidean gap 검사.
모든200Hz 실제링크pose와고정local collider corners 저장.
실행기의벡터외적과별도회전행렬로27개충돌체세계좌표/몸체수평범위를 재복원.
root 기준점·quaternion xyzw·관측pose를 대조. USD의정적pose를live값으로쓰지않음.
동결 안전형상에서 실제collider가 나가면 envelope_violation으로별도분류,성공배제.
전도기준 roll/pitch>.8rad 또는높이<.1m. 실제접촉력측정은아닙니다.
planner208경로없음/205현재위치점유/207계획시간초과와104/105제어중단 구분.
전신직접통과: 의자출구x3.65보다모든실제collider의min world-x가커져야함.
진입부터출구까지전신Y범위가의자사이[.18,1.07]에남아야하며외곽우회를세지않음.
이보수적판정의미확인이곧물리적으로불가능하다는뜻은아닙니다.

자료:
protocol.json: 본16회 조합/설정동결/SHA256.
geometry_profiles.json:계획용형상·패딩 단일정의. footprint.py:공통YAML생성.
results/calibration:최종 측정 원시bounds.csv/link_transforms.npz/geometry/파생summary.
results/calibration_dev1 및summary_initial_allowance.json:개발측정·초기여유보존.
results/dev1_*~dev3_*:개발실패와판정. 본16회와분리.
results/final1_*,final2_*:room최종12회. direct1_*,direct2_*:정렬Nav2최종4회.
results/physical1_*,physical2_*:별도저속물리진단2회.
각실행 trace.csv(10Hz),physics_trace.csv(200Hz),link_transforms.npz(실제링크pose).
collision_geometry.json:27개 충돌체의link-local8corners/링크경로.
scene_geometry.json:실제author한가구/형상/시작/목표/프로필. 제어기정답지도가아님.
scans.jsonl.gz/hit_paths.json/sensor_audit.json/leg_visibility.json:물리광선·대조·관측.
scene.png/navigation.gif:실제네이티브렌더. scene_snapshot.usda:장면참조스냅샷.
스냅샷의로봇자산은설치본/기존캐시를참조하므로완전독립패키지는아닙니다.
*_sources:실행직전소스. work/*_nav2.log/*_simulator.log:실제실행별로그.
results/final_verification.json:본16회독립판정. physical_verification.json:추가2회별도판정.
verification_negative_controls.json/footprint_boundary_checks.json:손계산·손상·전체통과반례.
outcome_diagnosis.json:최종위치/마지막계획/오류로그. release_audit.json:최종대조.
artifact_manifest.json/delivery_manifest.json:최종파일해시. figures/:비교그림.
parent_manifest.json:기존v3소스보존해시. sources.json:공식출처/로컬API근거.

분석(일반Python):
python check_verification.py
python check_footprint.py
python diagnose_outcomes.py
python verify_release.py
python verify_physical_release.py
python verify_dynamic_release.py
보고서(SDKPython;절대경로필수):
python.cmd D:\IsaacSim\projects\isaac_go2_deepc\navigation_footprint_v4\build_comparison_report.py
추가Nav2시험:
python pipeline.py --scenario pulled_chairs --profile measured --mission room --label 새이름 --gui
정렬진단은 --mission gate_aligned. 기존결과를덮어쓰지않습니다.
benchmark.py의당시조합/해시는protocol.json과실행별스냅샷에보존합니다.
physical_gate_batch.py도physical1/2가비어있을때만실행합니다.

GUI실행기(보조터미널없이Isaac화면):
D:\IsaacSim\launchers\29_Start_Go2_Measured_Room.vbs
D:\IsaacSim\launchers\30_Start_Go2_Measured_Chairs.vbs
D:\IsaacSim\launchers\31_Start_Go2_Aligned_Gate.vbs
D:\IsaacSim\launchers\32_Open_Go2_Footprint_Report.vbs
D:\IsaacSim\launchers\33_Start_Go2_LowSpeed_Gate.vbs
실행하면새demo_날짜_시각폴더에저장후닫힙니다. Docker엔진/다른컨테이너는정지하지않음.
추가저속진단33은순간전신형상가드를쓰며Nav2가없으므로Docker가필요없습니다.
새GUI주행도종료후독립원시검사를실행하고independent_verification.json에저장합니다.
