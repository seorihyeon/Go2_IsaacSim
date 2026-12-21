Go2 Navfn + MPPI Omni 비교 · navigation_mppi_v5

상태: 본평가16회 + 별도 자율목표2회 + 선행동작1회 + 개발/예비3회 = native22회 완료.
결론: 기존 방전체2/6 도착, Navfn+MPPI6/6 도착. 좁은 의자 틈 직접통과는양쪽0/2.
기본: 기존2/2(61.75~62.85초),MPPI2/2(51.85~52.15초).
의자인출: 기존0/2,MPPI우회2/2(55.65~56.25초).
주통로차단: 기존0/2,MPPI우회2/2(56.05~56.75초).
기존차단1회는단1프레임 측정범위1.206mm초과로보수적감시중단(3cm패딩안,장애물겹침없음).
이는Nav2계획실패로세지않고,그실행을계속했을때의도착가능성은미판정입니다.
본16회형상겹침/전도0,범위초과1프레임. MPPI본8회는세항목모두0.

중요한한계: 후진·횡이동명령은실제로전달되지만저속목표도달은아직불완전합니다.
별도뒤쪽목표: 후진명령12.1초,순x이동약-0.072m,최종오차0.796m,진행실패105.
별도옆쪽목표: 순y이동약0.704m,최종오차0.308m,진행실패105.
설정을바꿔이실패를성공으로만들거나,본비교성공률에별도목표실험을섞지않았습니다.
최종보고서: report.html. 원시집계: results/study_summary.json / aggregate.json.
검증: release_audit.json / delivery_manifest.json.
기존 navigation_footprint_v4, navigation_photo_v3은 수정하지 않습니다.

비교: measured 고정 전신 형상/3cm패딩을 유지한 Smac DUBIN+RPP 대 Navfn+MPPI Omni.
같은 방/기본·의자인출·주통로차단의 각2회 + 같은 의자인출 통로 앞 정렬 각2회.
본평가는 protocol.json trials와 매실행 SHA 검사로 고정합니다.
계산 중 물리가 기다리는 비실시간 시뮬레이션, 참값 위치·무잡음 센서입니다.
실제 Go2 SPORT 보행의 실험이나 성능 보장이 아닙니다.

횡이동·후진 선행 동작 검증:
python verify_maneuver.py
27개 collider 원시 링크를 독립 복원. 평가4200개 200Hz샘플에서 고정형상 초과0.
좌우±.2m/s,후진-.1m/s,대각수평크기.3m/s. 실제 이동 결과는 results/maneuver/independent_verification.json.

원본 실험 실행(기존 결과가 있으면 덮어쓰지 않음):
python batch.py
각 실행 raw: results/final* 폴더. 당시 실행 소스와 effective YAML: *_sources.
로그: work/batch_final.log, 각실행_nav2.log/_simulator.log/_live_controller.yaml.
센서 hit/scans,200Hz links/physics,10Hz raw/requested/applied/observed 명령,계획경로와 costmap을 보존합니다.

원시 판정 재검증:
python verify_trial.py final1_mppi_room_pulled_chairs
python check_contracts.py
python build_report.py
분석용 matplotlib 등은 D:/IsaacSim/dependencies/analysis_v7의 기존 CPython3.13 패키지를 사용합니다.
Isaac 실행 자체는 C:/isaacsim-6.2.0이며 프로젝트/결과는 D:입니다.

종료후1초정지+촬영230물리프레임도 기록합니다.
최종목표거리·모든축0명령·정지이동량·형상겹침/초과/전도 확인 없이 성공을 인정하지 않습니다.
전신 직접통과와 목적지도착은 다른 판정이며, 정렬 진단을 방전체 자율주행 성공에 포함하지 않습니다.

개발 실행은 pilot*이며 본평가에 포함하지 않습니다.
pilot1: 작은 명령으로 진행실패105. pilot2: 온도/경로가중치 조정후 기본방 도착.
최초sandbox자산접근실패 로그 및 주행전LF/CRLF 해시거절 사본도 work/results에 보존했습니다.

별도자율명령목표진단재현:
python run_motion_probes.py
본16회완료후에만실행하며,제어기설정은동일하고시작/목표만별도수정합니다.
motion_probes/probe_protocol.json과개별sources/원시로그를보존했습니다.
GUI 새MPPI: D:/IsaacSim/launchers/35_Start_Go2_MPPI_Chairs.vbs
보고서실행기: D:/IsaacSim/launchers/34_Open_Go2_MPPI_Report.vbs
GUI는별도pilot_gui결과를만들며평가성공률에포함하지않습니다.동시에다른실험을실행하지마십시오.

계산중물리대기때문에BT RateController hz=2설정과실제simtime기준계획발행주기는다릅니다.
기록의command_age_sim_s는최초명령전 sentinel -100을기준으로큰값이나올수있으며,
command_sequence=0인그구간에는적용명령이0입니다.이는이동중100초묵은명령을썼다는의미가아닙니다.
최소proxy간격은패딩이전고정측정범위기준이며실제순간collider거리/접촉력과다릅니다.
실물기체미접속.Go2 SPORT보행/실제SLAM/센서잡음/실시간성능은미검증입니다.
