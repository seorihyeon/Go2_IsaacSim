Go2 명령 속도·몸통 응답 MPPI 비교 v10 (2026-12-12)

보고서: report.html / D:\IsaacSim\launchers\40_Open_Go2_Command_Model_Report.vbs
뒤0.45m: 기존 MPPI 1/3, 후보 개선 0/3, 후보＋응답 모델 0/3 / 뒤0.9m: 기존 MPPI 1/3, 후보 개선 0/3, 후보＋응답 모델 1/3 / 옆1m: 기존 MPPI 1/1, 후보 개선 1/1, 후보＋응답 모델 0/1

기존 MPPI, 명령 기준 후보＋단순 follower, 같은 후보＋식별 몸통 응답을 비교했습니다.
동일 방·의자·Go2 policy·27 collider·3cm padding·입력 한계·비용함수·목표 판정·progress checker를 사용했습니다.
새 seed8621/8622/8623의 뒤쪽 목표18회와 seed8621의 옆 목표3회, 총21회를 완료했습니다.
개발seed8530은 본 결과에서 제외했습니다. 실물Go2 미접속.

학습 데이터: data/의38개 goal-free episode(24학습/8검증/6holdout), 1149.1초.
6구간 raw 몸통 상태/실제 u history＋다음 u → 다음 몸통 구간 평균/자세의 bounded NARX.
모델: response_model.json/.pt, response_weights.hpp. 코드와 이미지 전체 소스 해시는 protocol.json.
예측 개선과 실제 도달 성능은 별개입니다. report.html과 results/actual_input_model_accuracy.json을 함께 보세요.

핵심 원본:
 results/trial_metrics.csv, results/summary.json:21회 수치와 판정.
 results/<실험>/physics_trace.csv,trace.csv,link_transforms.npz,navigation.gif:실제 PhysX 궤적.
 results/<실험>_optimizer/:2000개 후보,몸통 예측,비용,가중치,SG전후,반환 계획,다른 모델 그림자 기록.
 results/<실험>_sync.json:관측ID·raw history·ACK·applied u.
 results/<실험>_sources/:그 실행의 실제 소스·설정·해시 스냅샷.
 evidence/:수기검사·오류주입·독립리뷰·같은 snapshot 비용 불변·부모보존 감사.
 DESIGN_ko.md:인과/좌표 정의,공정성,실패/개발이력과적용한계.

재현:
 frozen 프로젝트 원본은 그대로 보존하고 별도 복사본에서 새 label로 실행하세요.
 Docker image isaac-go2-command:v10, C:\isaacsim-6.2.0 및 D:\IsaacSim\env.cmd 필요.
 이미지 재빌드 전 root와instrumented의 header 사본이 일치해야 합니다.
 docker build -t <새tag> . ; 비교실행은 pipeline.py --label <새label> --mode original|command|identified --mission reverse_near|reverse_goal|lateral_goal --seed <seed> 구조입니다.
 protocol.json의동결검사를유지하므로공식동결결과를덮어쓰지않습니다. 새실험은새경로/새protocol로분리하세요.
 train_response.py를원본에서재실행하면학습파일이덮이므로새경로에서만사용하세요.

계산 중 물리시간은정지합니다. 10Hz실시간/SLAM/노이즈/실물SPORT응답 검증이아닙니다.
응급·종료zero의변화율예외도수치에포함했습니다. 목표반경.25m와사후안착조건은보고서에정확히구분했습니다.
이전v8/v9 전체manifest 원본을SHA256으로대조하여변경없음을확인했습니다.
