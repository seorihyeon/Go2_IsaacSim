Go2 의자·책상 회피 주행  ·  Navfn + Piecewise ARX MPPI  ·  2026-12-12
보고서  D:/IsaacSim/projects/isaac_go2_deepc/navigation_room_piecewise_v18/report.html
세 배치 × 2 seed  |  도달·정지 6/6  |  최종 25 cm 이내 성공 3/6  |  최소 간격 6.3 cm  |  충돌 사각형 겹침 0 표본
일반 주행 정체 재계획 0회  |  별도 4.5초 강제 정지에서 새 경로 확인 1회  |  별도 시험 도달·정지 성공
실행기  D:/IsaacSim/launchers/46_Open_Go2_Room_Piecewise_Report.vbs

배치  |  seed  |  도달·정지  |  시간 s  |  최종 오차 cm  |  최소 간격 cm  |  경로  |  후진 명령 s
기본 배치  |  9871  |  성공  |  52.7  |  22.9  |  8.5  |  중앙 직접 통과  |  0.0
의자 인출  |  9871  |  성공  |  56.2  |  24.0  |  11.4  |  외곽 우회  |  0.0
주통로 차단  |  9871  |  성공  |  56.3  |  24.8  |  10.1  |  외곽 우회  |  0.0
기본 배치  |  9872  |  성공  |  52.4  |  27.1  |  11.8  |  중앙 직접 통과  |  0.0
의자 인출  |  9872  |  성공  |  55.3  |  26.8  |  6.9  |  외곽 우회  |  0.0
주통로 차단  |  9872  |  성공  |  55.3  |  27.0  |  6.3  |  외곽 우회  |  0.0
정체 시험  |  9873  |  성공  |  56.7  |  21.2  |  6.8  |  central_aisle  |  0.0

일반 주행 집계에 강제 정지 시험은 포함하지 않았다. 후진 전용 우대와 방향 보너스 없이 명령을 선택했다.
기존 시뮬레이션용 전신 충돌 사각형과 Nav2 패딩 3 cm를 유지했다. 실제 기체와 연결하지 않았다.
재현 조건은 REPRODUCE_ko.md, 측정값은 results/trials.csv, 전역 경로 변경은 results/plan_changes.csv를 참고한다.
정체 복구 사건은 results/replans.json, 후진 후보와 정지 정보는 results/motion.csv에 있다.
각 results 하위 주행 폴더에는 수치 기록과 navigation.gif가 있다. *_optimizer 폴더는 압축 원본이다.
