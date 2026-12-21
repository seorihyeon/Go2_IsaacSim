Go2 가구 통과 실험 · navigation_office_v2

현재 상태: 2026-12-10 고정 설정12회 실행과 독립 검사 완료. GUI 실행기 추가 주행도 도착·원시 검사 통과. 도착7회/경로없음정지4회/주행중단1회.
1.2m·옆길우회·연속우회는각2/2도착,1m는1/2도착(다른1회Start occupied205),.8/.6m는각2/2경로없음정지.
실물에서의 통과 가능 폭이나 통계적 성공률로 일반화하지 않습니다.
위치: D:\IsaacSim\projects\isaac_go2_deepc\navigation_office_v2
기존 navigation_v1 및 차량 연구는 보존합니다.

대상: 의자6개(좌판·등받이·4cm다리), 책상2개(상판·다리·하부패널).
절차적으로 만든 연습용 치수이며 특정 실제품의 측정 모델은 아닙니다.
중앙 gate 폭1.2/1.0/.8m 통제, 중앙.7m＋외곽 우회로, 중앙.6m＋외곽 차단, 연속 좌우 우회 slalom.
중앙 gate 폭과 전체 환경의 최솟값은 구분합니다.

기술:
C:\isaacsim-6.2.0 native PhysX CPU + 제공 Go2 RL 보행 정책.
물리200Hz / 명령10Hz / Smac Hybrid-A* + RPP.
5cm 격자,1.0x.64m 보수적 평면형상, padding .08m, 계획 최소회전반경 .45m.
전진 명령 .3m/s 상한, yaw 명령 .7rad/s 상한. 측정 속도 상한을 뜻하지 않습니다.
센서: 721방향(.5도)x4높이(.12/.32/.46/.62m)의 실제 PhysX raycast_all.
자기 몸체를 제외한 nearest hit을 구하고, 방향별 네 높이 min을 가상2Dscan으로 투영.
지도에는 외곽 벽만, 가구는 물리 광선 관측으로만 전달합니다.
정확한 시뮬레이션 평면 위치와 방향, 잡음없음, 연산 대기 중 물리 일시정지.
컨테이너 isaac-go2-office-v2 / 이미지 isaac-go2-office:v2 /127.0.0.1:8878/ROS domain74.
실물 기체에 접속하지 않습니다.
DeePC는 사용하지 않은 기본 내비게이션입니다.

GUI (보조 터미널 창 없이 Isaac Sim 화면):
D:\IsaacSim\launchers\22_Start_Go2_Office.vbs: 책상·의자 연속 우회
D:\IsaacSim\launchers\24_Start_Go2_Office_1m.vbs:1m 통로
D:\IsaacSim\launchers\23_Open_Go2_Office_Report.vbs: 보고서
실행 후 로딩을 기다리면 자동 주행하고 새 results/demo_날짜_시각_조건에 저장 후 닫힙니다.
Docker Desktop과 위 이미지가 필요합니다. 정지 상태면 실행기가 Docker를 시작합니다.
새 이미지 재빌드 시 패키지 버전이 달라질 수 있으므로 environment.json의 ID와 구분하십시오.

자료:
protocol.json: 설정동결, 소스SHA256, 성공·실패 분류의 범위.
environment.json: 실제 설치·이미지·Smac 패키지 버전. sources.json: 기술 출처.
results/probe0/sensor_audit.json:2m앞4cm다리4개/2빔위상. 새센서관측,기존.6m스캔miss.
results/dev1_*: 개발 결과. results/final1_*,final2_*:동결후각2회.
각폴더 trace.csv:10Hz 실제 pose/명령/오류/scan시간.
physics_trace.csv:200Hz 실제 pose/자세/대체형상 간격. 독립 polygon-clipping으로 재검사.
scans.jsonl.gz:높이별 range/hit ID/투영값/시각/pose. hit_paths.json이 collider ID를 해석.
leg_visibility.json:다리별hit/최초시각/관측거리/가장가까운관측에서가림 확인.
scene_geometry.json:물리로 author한 부품 치수. 주행 제어기에 직접 전달하지 않습니다.
scene.png/navigation.gif:실제 native 렌더링. scene_snapshot.usda:장면 참조 스냅샷.
*_sources/:조건 시작 전 소스+manifest. work/*_nav2.log,*_simulator.log:실행 로그.
final_verification.json:성공 표시를 믿지 않고 원시 기록으로 재판정한 결과.
verification_negative_controls.json:손계산 정상예와state/command/pose 손상 검사.
artifact_manifest.json:최종 산출물SHA256. 보고서:report.html.
medium100_failure_diagnosis.json:1m 두 번째 실행의205중단과패딩기하대조.
실제geometry패딩여유최소약1.96cm가남아도5cm costmap에서는현재위치점유로판정됐습니다.
costmap cell스냅샷이없어격자화·방향이산화·추종편차의개별기여는분리하지못했습니다.

검증 기준:
Nav2 성공 + 거리.35m이내11표본(1초) + 명령0 + 최근1초 변위<.05m.
10Hz도착관측과해당200Hz물리끝표본의같은실제pose인지확인.
실제 planner208 경로없음·정지와207 계획시간초과/구현오류/추종실패를구분.
보수적proxy의형상겹침은실제발접촉힘/개별발디딤검증이아닙니다.
.8m는padding포함계획폭경계,.6m는현재proxy에대한불가조건이며실물한계가아닙니다.
.5도빔간격은5m에서4.36cm이므로가늘거나가려진다리를항상관측하는것은아닙니다.
네높이사이의모든물체/가로대를보장하지않으며실제장착센서의자기가림/노이즈도재현하지않았습니다.

분석 (일반 Python):
python check_verification.py
python analyze.py --label final1
python analyze.py --label final2
python verify_release.py
보고서 (SDK Python):
python.cmd D:\IsaacSim\projects\isaac_go2_deepc\navigation_office_v2\build_report.py
새 시험은 python pipeline.py --scenario slalom --label 새이름 --gui
기존 결과를 덮어쓰지 않습니다. 여섯 조건2회는 benchmark.py이며 final1/final2가 없는 상태에서만 실행하십시오.
새benchmark는조건별동결해시를확인하고결과에따라몰래재시도하거나재튜닝하지않습니다.

독립 설계검토:
validate-fix-design에따라슬라럼/관측충분성/오류분리검토를반영했습니다.
검사기의자가성공fallback과10/200Hz연결누락도수정후손상검사와별도재검토를통과했습니다.
실물 SPORT펌웨어와현재제공RL정책은다르며실물/실시간검증주장은하지않습니다.
