Go2 후보 prior·γ 교차항 수정 비교 v11 (2026-12-12)

보고서: report.html / D:\IsaacSim\launchers\41_Open_Go2_Proposal_Prior_Report.vbs
뒤0.45m: 기존 MPPI 1/3, 새후보+옛교차항 0/3, 새후보+critic-only 0/3 / 뒤0.9m: 기존 MPPI 0/3, 새후보+옛교차항 1/3, 새후보+critic-only 0/3 / 옆1m: 기존 MPPI 1/1, 새후보+옛교차항 1/1, 새후보+critic-only 1/1
근거리 사전운영기준(수정형3/3도달+최종시점<=.25m) 통과: False

새후보는45종×10지속primitive+1550상관Gaussian+하드투영을그대로사용합니다.
수정형은uniform슬롯prior의KL목적에따른critic-onlyGibbs입니다. 같은bank의교차항을0으로둔것과수치적으로같습니다.
원형연속Gaussian기준분포의정확한중요도보정이아니며기준목적을현재bank로재정의했습니다.
원형/수정전의γ.015는유지,수정형은해당항을사용하지않습니다. NN/샘플러/제약/5critic/T/SG/guard변경과재학습은없습니다.

본비교: 새seed8731/8732/8733 뒤두목표18회+seed8731옆목표3회=21회.
개발8650은별도3회입니다. 기존도달·정지와최종시점<=25cm부분집합을별도표시합니다.
최종시점25cm는정지전구간25cm유지나수학적안정성증명이아닙니다.
sourceACK를이전행과맞춘완전1초구간의접근부족/몸통정체시간도CSV와JSON에포함합니다.

중요파일:
 protocol.json: 동결소스·이미지·새seed일정·사전정체/성공기준.
 DESIGN_ko.md: 정확한목적과한계,모드매핑및보존조건.
 results/trial_metrics.csv,summary.json,stagnation.json: 전체21회수치·1초구간판정.
 results/score_diagnostics.json: 실제설정대조·비용float32 byte검사·동일bank대안점수(guard전).
 results/actual_input_model_accuracy.json,prediction_coverage.json: 실제미래입력으로재예측한오차/포함범위.
 results/<실험>/: 실제physics_trace/trace/link_transforms/GIF/렌더링/감사.
 results/<실험>_optimizer/: 전체2000후보·NN예측·critic/legacy/prior비용·실제가중치·SG/투영/guard/ACK.
 results/<실험>_sources/: 해당실험의소스·효과적YAML·해시.
 evidence/:독립리뷰·C++수기/mutation·같은snapshot검증·부모보존·실제이미지대조.

근거리 수정형 최종거리 중앙값: 0.355m,몸통정체 중앙값: 11s.
실물Go2/SPORT/SLAM/잡음 검증이 아닙니다. 계산중물리는정지하며10Hz실시간운용으로일반화하지않습니다.
같은방배치이지만이번시험은입구의짧은뒤/옆목표입니다. 순수후진만의성공조건은아닙니다.

재현은원본을보존한새폴더에서새label로진행하세요. 실제이미지isaac-go2-prior:v11과C:\isaacsim-6.2.0이필요합니다.
pipeline.py --label <새label> --mode original|identified|prior --mission reverse_near|reverse_goal|lateral_goal --seed <seed>
공식21회는batch_v11.py,감사는verify_v11.py입니다. 동결폴더의결과·모델을덮어쓰지마세요.
새결과는새경로·새protocol로구분하고Docker빌드시header사본과controller_contract.json생성규칙을유지하세요.
