Go2 혼합 응답 모델·후보 개선 v13 (2026-12-12)
보고서: report.html
뒤0.45m: 기존MPPI 0/3(최종25cm 0/3), 수정전 0/3(최종25cm 0/3), 모델개선 2/3(최종25cm 2/3), 모델+후보 3/3(최종25cm 3/3), 직접선택 3/3(최종25cm 2/3) / 뒤0.9m: 기존MPPI 1/3(최종25cm 0/3), 수정전 0/3(최종25cm 0/3), 모델개선 3/3(최종25cm 3/3), 모델+후보 3/3(최종25cm 3/3), 직접선택 3/3(최종25cm 3/3) / 옆1m: 기존MPPI 1/1(최종25cm 0/1), 수정전 1/1(최종25cm 0/1), 모델개선 1/1(최종25cm 1/1), 모델+후보 1/1(최종25cm 1/1), 직접선택 1/1(최종25cm 1/1)
사전 best3/3 운영기준 통과: False

학습/검증/최종확인=65/14/12개. 새36개990.8초수집, v12중복r2와재생/주행학습제외.
모델검증주게이트:mixed_model_validation.json. 35회주평가는새seed8841/8842/8843,개발8850별도.
5군으로모델·후보·선택변경분리. best는SG없는최소비용안전후보직접선택으로가중평균MPPI와다름.
동일입력/기하/비용제약,실제ACK↔200Hz물리↔몸통/링크검증,정체/도달/최종거리분리.
파일안내:
 DESIGN_ko.md:설계와한계 / protocol.json:동결소스·이미지·일정
 data_protocol.json:91개데이터분할,수집명령·path / mixed_model_validation.json:예측검증
 results/summary.json,trial_metrics.csv,stagnation.json,actual_input_prediction.json
 results/<실행>/:실제trace·physics·링크·GIF·감사 / <실행>_optimizer/:전체후보/비용/선택/계획
 evidence/:독립검토·배포검사·변형검사·기존런타임실제보존·부모원본보존

실물Go2/SPORT·센서잡음/SLAM·실시간·다른물리계의검증은아님. 계산중물리는정지함.
재현은원본을보존한새폴더/새label에서진행. runtime:isaac-go2-mixed:v13,C:\isaacsim-6.2.0.
