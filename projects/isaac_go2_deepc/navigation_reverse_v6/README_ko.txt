Go2 가까운 뒤쪽 목표: 조건부 후진 우선 MPPI 비교
2026-12-11 / 실물 미접속 / 프로젝트: D:\IsaacSim\projects\isaac_go2_deepc\navigation_reverse_v6

먼저 report.html을 여십시오. 개별 영상과 원시자료까지 연결했습니다.
정확한 결과 수치는 results/aggregate.json 및 각 실행의 verification.json에 있습니다.

최종 결과
- 뒤0.45m: 공통상한 기존/후진+저속비용/후진선호만/원래상한 모두0/2.
- 뒤0.9m: 후진선호만1/2, 나머지모두0/2. 안정적인 후진 도착은 미달성.
- 옆1m: 공통상한 기존/후진+저속비용 각각2/2.
- 방세배치: 기존4/6,후진+저속비용6/6. 비후진목표의 후진선호 활성시간은0초.
- 기존방 미도착중1회는뒤쪽전신범위0.642mm초과 한표본 감시중단.3cm패딩안,장애물겹침없음.
  이경우도착가능성미확인.마지막0명령관측1.15초라엄격정지판정도미확인.
- 전체32회 장애물형상겹침/전도0. 고정전신범위감시초과는위1표본.
- 정지출발 지속후진속도: 명령-.10 약.005m/s,명령-.12 약.092m/s(마지막2초 기준).
  실물SPORT의보편적인deadband가아니며회전혼합/보행상태에따른반응차이가남습니다.

구현
- Nav2 Jazzy1.3.14의 실제 MPPI CriticFunction C++ plugin: critic/go2_goal_motion.cpp.
- 가까운 최종 목표와 현재 경로가 모두 뒤쪽이면 전진/횡이동/불필요한 회전에 보조 비용.
- reference 최소 속도를 출력에 강제하는 후처리가 아니라, MPPI 후보의 soft cost입니다.
- goal tolerance 안에서는 끄고, 3초간 4cm 새 최선 진전이 없으면 해당 목표에서 해제합니다.
- 측정 명령 크기 이하를 피하는 저속 응답 비용과 후진 선호 효과를 분리합니다.

비교군
existing: vanilla MPPI, 공통 후진 상한0.15m/s.
reverse: 후진 선호+저속 응답 비용, 동일 공통 상한0.15m/s.
preference: 후진 선호만, 동일 공통 상한0.15m/s. 뒤쪽 목표만의 추가 분리 비교.
original: v5 그대로의 후진 상한0.10m/s. 뒤쪽 목표 참고군이며 공통 상한 비교와 분리.

본 비교24회 = 2구성 x 6조건 x 2반복.
조건: 뒤0.45m,뒤0.9m,옆1m,기본 방,의자인출 방,주통로차단 방.
후진 선호만4회,원래 상한 참고4회를 더해 최종32회.
별도 응답68조건은4개 native 세션에서 명령별 로봇/정책 초기화 후 측정.
개발 파일럿4회는 최종 평가와 별도 보존. 반복은 랜덤 물리 seed 실험이 아닙니다.

형상/환경
v5의 실제27충돌체 및 고정bounds x[-.53,.38],y[-.37,.39]m와 각측3cm 패딩 유지.
같은 사진 추정 방 배치, Navfn Dijkstra, MPPI Omni, 같은 BT와 제약.
Isaac Sim6.2 native 제공 Go2 RL 정책. 물리200Hz,명령10Hz.
참값 평면 위치와 무잡음 scene raycast. 계산 중 물리가 대기하므로 실시간 성능 주장이 아닙니다.
새 명령 callback을 받았어도 바로 그 단계 관측에 대한 명령이라는 인과적 동기화까지 입증하지는 않았습니다.
실제 Go2 SPORT의 저속 응답이나 현장 안전을 검증한 결과가 아닙니다.
이전navigation_mppi_v5, 차량 연구는 수정하지 않았습니다.

판정
원래 판정: Nav2 성공,최종오차<=.35m,마지막1초 전체0명령/작은 순드리프트,물리사고 없음.
새 엄격 판정: 마지막0명령 전환부터 최대변위<=5cm,최소2초 관측까지 추가.
원래 도착과 새 정지 기준을 함께 표기합니다. 실패 종료 시간을 도착 시간으로 쓰지 않습니다.
후진 명령 비율, 실제 초기몸좌표 후방 이동, 방향변화, 도착을 따로 기록합니다.
고정범위 초과와 실제 장애물 겹침도 별개입니다. 원시 링크 변환으로 전신을 재구성했습니다.

자료
protocol.json: 최종 평가 전 동결된 소스/설정 해시,실행순서,역할,제약.
controller_contract.json: 공통 한계와 개발 단계에서 정한 명령 목표값.
results/eval*: final32 raw trace/200Hz physics/link transforms/scene/scans/영상/verification.
results/*_sources: 실행별 소스 사본과 유효 Nav2 YAML,파일 해시.
results/response_*: 저속 응답 raw/독립 계산.
results/pilot*: 실패를 포함한 개발 실행. 최종 성공률에서 제외.
work/eval*_*: 실제 Nav2 parameter dump,plugin 로그,실행 로그.
results/release_audit.json: 배포 재검증.
delivery_manifest.json: 파일 SHA256 목록(캐시/자기 자신 제외).

재현
Docker Desktop 및 C:/isaacsim-6.2.0 설치와 NVIDIA assets 접근이 필요합니다.
이미지: isaac-go2-reverse:v6. Dockerfile로 기존isaac-go2-mppi:v5 위에 critic을 빌드.
python pipeline.py --label pilot_reproduce --mode reverse --scenario baseline --mission reverse_near
후진 선호만을 재현하려면 --mode preference,0.9m 뒤쪽은 --mission reverse_goal입니다.
GUI가 필요하면 --gui. 명령은 새로운 결과폴더만 만들며 기존 결과를 덮어쓰지 않습니다.
파일럿 prefix는 개발실행을 뜻합니다. 평가용 eval은 protocol의 동결 해시를 검사합니다.
python batch.py는 이미 검증된32회 결과를 보존하며 재실행하지 않습니다.
python build_report.py / python verify_release.py로 결과표와 배포 검증을 재생성합니다.
전용 컨테이너isaac-go2-reverse-v6,loopback8884,ROS_DOMAIN_ID80만 사용합니다.
핵심 코드/설정은 최종 평가 중 고치지 않았으며 실패 결과도 보존했습니다.
