Go2 후진 정체 원인 분리 (2026-12-12)
보고서: report.html
주26회 + 성분16회 = 실제 Isaac Sim42회. 제어기·정책 수정 및 모델 재학습 없음.
순수저속후진과 실제혼합명령의 직접물리응답,고정NARX예측오류를 분리함.
기존v11결과는그대로보존. 실제Go2 SPORT의후진응답으로일반화하지않음.
protocol.json / ablation_protocol.json: 입력·원본hash·동결probe.
results/steady_response.csv / diagnosis.json: 전체42회물리·모델수치.
results/<세계>/<실행>/physics.npz: 200Hz root·링크·입력,trace.csv:10Hz 몸통속도.
evidence/prediction_deployment_parity.json: 저장C++배포식과NumPy9프레임대조,잘못된입력offset거부.
재현은원본결과를덮어쓰지않는별도폴더에서기존정책·입력파일로실행.
