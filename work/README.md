# 초기 실험과 센서 수집 도구

[전체 실험 목록](../projects/isaac_go2_deepc/README.md) · [오프라인 검증](../docs/testing.md)

v20~v22는 실행 코드와 결과를 별도 폴더에 보관했다. 이후 보행 실험에서도 [v22 채점 코드](go2_unitree_v22/score.py)의 발 위치 계산과 물리 설정을 공유한다.

| 실험 | 실행·분석 코드 | 결과 |
| --- | --- | --- |
| v20 평지 정책과 턱 통과 | [주행](go2_step_v20/sweep.py) · [채점](go2_step_v20/score.py) | [실험 기록](../projects/isaac_go2_deepc/step_v20/report.md) |
| v21 접촉력과 미끄럼 | [계측](go2_contact_v21/measure.py) · [분석](go2_contact_v21/analysis.py) | [시행별 요약](../projects/isaac_go2_deepc/contact_v21/summary.csv) |
| v22 공개 정책 | [위치 제어](go2_unitree_v22/run.py) · [토크 제어](go2_unitree_v22/sensitivity.py) | [정책별 비교](../projects/isaac_go2_deepc/unitree_v22/summary.csv) |
| v23 보행기 | [예비 설정](go2_classical_v23/) · [본시험 제어기](../projects/isaac_go2_deepc/classical_walk_v23/gait.py) | [속도별 결과](../projects/isaac_go2_deepc/classical_walk_v23/raw/summary.csv) |

[카메라와 라이다 수집 스크립트](go2_multimodal_dataset/collect.py)는 별도 시뮬레이션 실험이다. 수집 데이터는 포함하지 않았다.
