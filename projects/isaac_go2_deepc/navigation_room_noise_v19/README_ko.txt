Go2 위치 추정 오차와 거리 센서 잡음 시험  ·  2026-12-12
보고서  D:/IsaacSim/projects/isaac_go2_deepc/navigation_room_noise_v19/report.html
기존 무잡음 → 관측 오차  |  도달·정지 6/6 → 4/6  |  최종 25 cm 성공 3/6 → 4/6
최소 간격 6.3 → 8.0 cm  |  양쪽 도착 5쌍 평균 최종 오차 25.2 → 21.6 cm
실행기  D:/IsaacSim/launchers/47_Open_Go2_Room_Noise_Report.vbs

고정된 Navfn + Piecewise ARX MPPI, 기존 배치마다 2개 seed, 별도 정체 시험 1회다.
초기 편향 4 cm와 ±1°, 시간 상관 오차, 거리 잡음 표준편차 2 cm와 미검출 2%를 가정했다.
실물 Go2를 사용하지 않았고 오차 분포는 가정한 값이다. 35 cm 도달·정지와 최종 25 cm 성공을 구분했다.

배치 | seed | 무잡음 → 오차 최소 간격 cm | 무잡음 → 오차 종료 거리 cm
기본 배치 | 9871 | 8.5 → 12.9 | 22.9 → 19.8
의자 인출 | 9871 | 11.4 → 13.3 | 24.0 → 21.9
주통로 차단 | 9871 | 10.1 → 11.6 | 24.8 → 21.4
기본 배치 | 9872 | 11.8 → 12.7 | 27.1 → 25.3
의자 인출 | 9872 | 6.9 → 8.6 | 26.8 → 867.6
주통로 차단 | 9872 | 6.3 → 8.0 | 27.0 → 19.6
정체 시험 | 9873 | 6.8 → 9.9 | 21.2 → 20.9

결과는 results/paired.csv, 정지 명령 전후는 results/endpoint.csv, 실현 오차는 results/noise.csv에 있다.
과정과 판정은 REPRODUCE_ko.md를 참고한다. 비교 대상은 기존 navigation_room_piecewise_v18 폴더에 있다.
