# Go2 실험 목록

[저장소 첫 화면](../../README.md) · [연구 과정에서 내린 판단](../../docs/decisions.md) · [검사 실행 방법](../../docs/testing.md) · [초기 실험 도구](../../work/README.md)

실험 이름을 누르면 해당 버전의 설명을 읽을 수 있다. 원본 실험 노트에는 당시 PC의 경로와 공개하지 않은 원시 기록을 사용하는 절차도 남아 있다. 마지막 열은 이 저장소에서 열 수 있는 자료다.

## [실내 주행과 장애물 회피](../../docs/navigation.md)

| 버전 | 실험 | 주요 코드 | 결과·기록 |
| --- | --- | --- | --- |
| [v1](navigation_v1/) | [기본 장애물과 차단 통로](navigation_v1/README_ko.txt) | [run_navigation.py](navigation_v1/run_navigation.py) | [protocol.json](navigation_v1/protocol.json) |
| [v2](navigation_office_v2/) | [가구 사이 통로 폭과 우회](navigation_office_v2/README_ko.txt) | [run_navigation.py](navigation_office_v2/run_navigation.py) | [protocol.json](navigation_office_v2/protocol.json) |
| [v3](navigation_photo_v3/) | [의자 배치와 주통로 차단](navigation_photo_v3/README_ko.txt) | [layout.py](navigation_photo_v3/layout.py) | [protocol.json](navigation_photo_v3/protocol.json) |
| [v4](navigation_footprint_v4/) | [전신 충돌 범위와 좁은 통로](navigation_footprint_v4/README_ko.txt) | [calibrate_footprint.py](navigation_footprint_v4/calibrate_footprint.py) | [study_summary.json](navigation_footprint_v4/results/study_summary.json) |
| [v5](navigation_mppi_v5/) | [Navfn과 전방향 MPPI](navigation_mppi_v5/README_ko.txt) | [control.py](navigation_mppi_v5/control.py) | [study_summary.json](navigation_mppi_v5/results/study_summary.json) |
| [v6](navigation_reverse_v6/) | [후진 선호와 저속 비용](navigation_reverse_v6/README_ko.txt) | [go2_goal_motion.cpp](navigation_reverse_v6/critic/go2_goal_motion.cpp) | [study_summary.json](navigation_reverse_v6/results/study_summary.json) |
| [v7](navigation_mppi_diagnosis_v7/) | [후진 후보와 출력 정체](navigation_mppi_diagnosis_v7/README_ko.txt) | [optimizer.cpp](navigation_mppi_diagnosis_v7/instrumented/optimizer.cpp) | [findings_ko.txt](navigation_mppi_diagnosis_v7/findings_ko.txt) |
| [v8](navigation_mppi_sync_v8/) | [관측 동기화와 후보 선택](navigation_mppi_sync_v8/README_ko.txt) | [optimizer.cpp](navigation_mppi_sync_v8/instrumented/optimizer.cpp) | [summary.json](navigation_mppi_sync_v8/results/summary.json) |
| [v9](navigation_reverse_failure_v9/) | [저속 후진 실패 원인](navigation_reverse_failure_v9/README_ko.txt) | [analyze_existing.py](navigation_reverse_failure_v9/analyze_existing.py) | [diagnosis_summary.json](navigation_reverse_failure_v9/results/diagnosis_summary.json) |
| [v10](navigation_command_model_v10/) | [명령과 몸통 응답 분리](navigation_command_model_v10/DESIGN_ko.md) | [command_core.hpp](navigation_command_model_v10/command_core.hpp) | [trial_metrics.csv](navigation_command_model_v10/results/trial_metrics.csv) |
| [v11](navigation_proposal_prior_v11/) | [후보 생성 분포와 비용](navigation_proposal_prior_v11/DESIGN_ko.md) | [proposal_score.hpp](navigation_proposal_prior_v11/proposal_score.hpp) | [trial_metrics.csv](navigation_proposal_prior_v11/results/trial_metrics.csv) |
| [v12](navigation_reverse_response_diagnosis_v12/) | [순수 후진과 혼합 명령](navigation_reverse_response_diagnosis_v12/README_ko.txt) | [analyze_diagnosis.py](navigation_reverse_response_diagnosis_v12/analyze_diagnosis.py) | [steady_response.csv](navigation_reverse_response_diagnosis_v12/results/steady_response.csv) |
| [v13](navigation_mixed_response_v13/) | [혼합 응답 모델과 구조화 후보](navigation_mixed_response_v13/DESIGN_ko.md) | [candidate_policy.hpp](navigation_mixed_response_v13/candidate_policy.hpp) | [trial_metrics.csv](navigation_mixed_response_v13/results/trial_metrics.csv) |
| [v14](navigation_arx_comparison_v14/) | [ARX 계열과 신경망 비교](navigation_arx_comparison_v14/REPRODUCE_ko.md) | [models.py](navigation_arx_comparison_v14/models.py) | [trials.csv](navigation_arx_comparison_v14/results/trials.csv) |
| [v15](navigation_mixed_stall_diagnosis_v15/) | [정체 구간의 예측 오차](navigation_mixed_stall_diagnosis_v15/README_ko.md) | [study.py](navigation_mixed_stall_diagnosis_v15/study.py) | [forecast.csv](navigation_mixed_stall_diagnosis_v15/results/forecast.csv) |
| [v16](navigation_imm_comparison_v16/) | [모델 전환과 IMM](navigation_imm_comparison_v16/REPRODUCE_ko.md) | [imm.py](navigation_imm_comparison_v16/imm.py) | [trials.csv](navigation_imm_comparison_v16/results/trials.csv) |
| [v17](navigation_mode_cost_v17/) | [모드별 비용](navigation_mode_cost_v17/REPRODUCE_ko.md) | [mode_paths.py](navigation_mode_cost_v17/mode_paths.py) | [trials.csv](navigation_mode_cost_v17/results/trials.csv) |
| [v18](navigation_room_piecewise_v18/) | [가구가 있는 방에서 재계획](navigation_room_piecewise_v18/REPRODUCE_ko.md) | [recovery.py](navigation_room_piecewise_v18/recovery.py) | [trials.csv](navigation_room_piecewise_v18/results/trials.csv) |
| [v19](navigation_room_noise_v19/) | [위치와 거리 관측 오차](navigation_room_noise_v19/REPRODUCE_ko.md) | [observation_noise.py](navigation_room_noise_v19/observation_noise.py) | [paired.csv](navigation_room_noise_v19/results/paired.csv) |

## [평지 보행과 턱 통과](../../docs/gait.md)

| 버전 | 실험 | 주요 코드 | 결과·기록 |
| --- | --- | --- | --- |
| [v20](step_v20/) | [평지 정책의 단일 턱 통과](step_v20/report.md) | [sweep.py](../../work/go2_step_v20/sweep.py) | [trials.csv](step_v20/trials.csv) |
| [v21](contact_v21/) | [접촉력과 미끄럼](contact_v21/summary.csv) | [analysis.py](../../work/go2_contact_v21/analysis.py) | [groups.csv](contact_v21/groups.csv) |
| [v22](unitree_v22/) | [공개 정책의 위치·토크 제어](unitree_v22/README.md) | [run.py](../../work/go2_unitree_v22/run.py) | [summary.csv](unitree_v22/summary.csv) |
| [v23](classical_walk_v23/) | [대각선 보행과 정지](classical_walk_v23/README.md) | [gait.py](classical_walk_v23/gait.py) | [summary.csv](classical_walk_v23/raw/summary.csv) |
| [v24](classical_step_v24/) | [단일 턱 오르기와 내리기](classical_step_v24/README.md) | [run_steps.py](classical_step_v24/run_steps.py) | [summary.csv](classical_step_v24/summary.csv) |
| [v25](classical_lift_v25/) | [발 들기 높이](classical_lift_v25/README.md) | [run_lift.py](classical_lift_v25/run_lift.py) | [summary.csv](classical_lift_v25/summary.csv) |
| [v26](classical_swing_v26/) | [스윙 궤적과 착지 시점](classical_swing_v26/README.md) | [swing.py](classical_swing_v26/swing.py) | [summary.csv](classical_swing_v26/summary.csv) |

## [모델 식별과 예측 제어](../../docs/gait.md)

| 버전 | 실험 | 주요 코드 | 결과·기록 |
| --- | --- | --- | --- |
| [v27](foot_id_v27/) | [발 위치와 몸통 응답 식별](foot_id_v27/README.md) | [arx.py](foot_id_v27/arx.py) | [scores.csv](foot_id_v27/scores.csv) |
| [v28](contact_mpc_v28/) | [접촉 상태를 반영한 ARX-MPC](contact_mpc_v28/README.md) | [controller.py](contact_mpc_v28/controller.py) | [summary.csv](contact_mpc_v28/summary.csv) |
| [v29](paired_response_v29/) | [발별 양·음 보정](paired_response_v29/README.md) | [matching.py](paired_response_v29/matching.py) | [strata.csv](paired_response_v29/strata.csv) |
| [v30](response_mpc_v30/) | [측정된 입력 응답과 MPC](response_mpc_v30/README.md) | [measured.py](response_mpc_v30/measured.py) | [pairs.csv](response_mpc_v30/pairs.csv) |

## [뒷발 착지와 하중 배분](../../docs/gait.md)

| 버전 | 실험 | 주요 코드 | 결과·기록 |
| --- | --- | --- | --- |
| [v31](hind_fsm_v31/) | [뒷발의 전방 착지 보정](hind_fsm_v31/README.md) | [landing.py](hind_fsm_v31/landing.py) | [summary.csv](hind_fsm_v31/summary.csv) |
| [v32](edge_fsm_v32/) | [모서리와 착지 위치 예측](edge_fsm_v32/README.md) | [landing.py](edge_fsm_v32/landing.py) | [predictions.csv](edge_fsm_v32/predictions.csv) |
| [v33](clearance_fsm_v33/) | [발 높이에 따른 전진 지연](clearance_fsm_v33/README.md) | [landing.py](clearance_fsm_v33/landing.py) | [paired_summary.csv](clearance_fsm_v33/paired_summary.csv) |
| [v34](terrain_v34/) | [지형을 반영한 몸통 자세](terrain_v34/README.md) | [landing.py](terrain_v34/landing.py) | [by_height.csv](terrain_v34/by_height.csv) |
| [v35](hind_load_v35/) | [뒷발 통과 중 하중 배분](hind_load_v35/README.md) | [balance.py](hind_load_v35/balance.py) | [by_height.csv](hind_load_v35/by_height.csv) |

## [연속 계단](../../docs/stairs.md)

| 버전 | 실험 | 주요 코드 | 결과·기록 |
| --- | --- | --- | --- |
| [v36](stairs_v36/) | [5단 계단의 단별 지지](stairs_v36/README.md) | [judge.py](stairs_v36/judge.py) | [by_height.csv](stairs_v36/by_height.csv) |
| [v37](preview_pose_v37/) | [두 시점의 몸통 자세 계획](preview_pose_v37/README.md) | [preview.py](preview_pose_v37/preview.py) | [by_height.csv](preview_pose_v37/by_height.csv) |
| [v38](speed_sweep_v38/) | [계단 등반 속도](speed_sweep_v38/README.md) | [speed_trot.py](speed_sweep_v38/speed_trot.py) | [height.csv](speed_sweep_v38/height.csv) |

v22의 [토크 제어 결과](unitree_v22_pd/audit.csv)는 위치 제어와 별도로 보관했다. [센서 수집 실험](../../work/go2_multimodal_dataset/collect.py)은 이 버전 번호에 포함되지 않는다.
