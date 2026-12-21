"""Evidence-bounded interpretation; no controller coefficients are changed."""
import json,html
from pathlib import Path
R=Path(__file__).resolve().parent;s=json.loads((R/'results/summary.json').read_text());proposal=json.loads((R/'results/proposal_analysis.json').read_text());accuracy=json.loads((R/'results/model_accuracy_aggregate.json').read_text())
t=next(t for t in proposal['trials'] if t['trial']=='eval8621_identified_reverse_near_baseline');f=min(t['frames'],key=lambda f:abs(f['t']-7.));assert abs(f['t']-7)<1e-6
best=sum(f['best_critics'].values());reverse=sum(f['pure_reverse_critics'].values());raw=dict(trial=t['trial'],frame=f,body_prediction_metrics=accuracy,
    interpretation='Same-bank exact score ranking mechanism only. No gamma-zero closed-loop success or stall-resolution experiment was conducted.')
(R/'evidence/cost_ranking_case.json').write_text(json.dumps(raw,indent=2),encoding='utf-8')
lines=[]
for goal in ['reverse_near','reverse_goal','lateral_goal']:
    group=[a for a in s['aggregates'] if a['mission']==goal];lines.append(goal+': '+', '.join(a['mode']+f" {a['success']}/{a['n']} (final<=.25: {a['final_within_25']}/{a['n']})" for a in group))
text='''명령·몸통 응답 분리 비교의 해석 (2026-12-12)

구현: 실제 적용 명령 u에서 후보를 만들고, raw 몸통 평균 속도 v와 별도로 예측합니다.
동결된21회와개발실행을분리했고,모든평가를새seed로수행했습니다.
'''+ '\n'.join(lines)+f'''

goal-free holdout에서 응답 모델의3초 위치오차는 median .018m/p90 .079m로,단순 follower의 .156m/.438m보다낮았습니다.
그것만으로 주행 전반이 좋아졌다고 결론 내릴 수는 없습니다. 가까운목표의정체가남고,먼목표도조건부성공입니다.
실제 입력을 맞춘 주행 중 예측 오차는 results/actual_input_model_accuracy.json에 기록했습니다.
3초연속fresh구간만대상이므로빠른성공실행은빠질수있습니다. 포함실행/창수와제외목록을보고서에공개했습니다.

확정한 점수 메커니즘: C/seed8621/뒤0.45m/sim t7.0에서 순수후진 후보의 전체critic합 {reverse:.6f}는
최소점수후보#{f['best_index']}의 {best:.6f}보다낮았지만,gamma점수 {f['pure_reverse_gamma_score']:.6f} 대 {f['best_gamma_score']:.6f}를더하면
최종비용 {f['pure_reverse_cost']:.6f} 대 {f['best_cost']:.6f}로순위가뒤집힙니다.
즉관측된정체프레임에서gamma교차항이순수후진의순위를낮추는것은직접확인됩니다.
출력은그뒤softmax평균/SG/투영/guard를거치므로최소점수후보를직접적용했다는뜻은아닙니다.
새혼합/상관/투영proposal에서원형Gaussian교차항을정확한중요도보정으로해석할수없고,이번에는동일heuristic점수로남겼습니다.
gamma를뺀동일bank재점수화는최종guard전가상입력까지이며,이를실제적용했을때도달하거나정체가해소되는지는미검증입니다.
따라서이를NARX/MPPI/Go2의보편적인방법한계로분류할수없습니다.

측정의무결성:명령/속도혼합·history·offset·좌표·Gaussian분기오류주입,ACK→200Hz실제입력/몸통상태/정지tail감사,
동일snapshot주평가비용불변,이미지전체소스해시대조를수행했습니다.학습모델선택과새seed결과조정은분리했습니다.
이범위에서미적용명령/중복최적화가실패를설명하는증거는없습니다.
실물Go2/SPORT/SLAM/센서잡음/실시간실행의검증결과가아닙니다.
'''
(R/'findings_ko.txt').write_text(text,encoding='utf-8')
note=f'''<h2>결과를 어떻게 해석해야 하나</h2><p><strong>명령·몸통 속도의 분리와 별도 데이터 예측 개선은 확인했지만, 일관된 목표 도달 개선은 확인하지 못했습니다.</strong> 가까운 뒤쪽 목표의 정체가 남고 먼 목표의 성공도 seed에 따라 달라집니다. 명령 미적용이나 동일 관측 반복 최적화가 이번 실패를 설명하는 증거는 감사에서 발견되지 않았습니다.</p>
<p>비용 설계의 남은 쟁점은 별도로 확인했습니다. 식별 응답 방식의 seed8621, 뒤0.45m, sim t7.0에서 순수후진의 <em>전체 critic 합</em>은 {reverse:.3f}, 최소점수 후보 #{f['best_index']}는 {best:.3f}입니다. 순수후진이 더 낮은 critic 비용인데도 γ 점수 {f['pure_reverse_gamma_score']:.3f} 대 {f['best_gamma_score']:.3f}를 더하면 최종 비용은 {f['pure_reverse_cost']:.3f} 대 {f['best_cost']:.3f}로 순위가 바뀝니다. 출력은 그 뒤 softmax 평균·SG·투영·guard를 거치므로 최소후보를 직접 적용했다는 뜻은 아닙니다.</p>
<p>이것은 정체가 관측된 상태에서 γ 교차항이 순수후진 후보의 순위를 낮추는 점수 기전의 직접 증거입니다. 새 proposal에서 γ 항을 원형 Gaussian 중요도 보정으로 해석할 수 없다는 설계상의 제약과 관련됩니다. γ 제거의 동일-bank 재점수화는 최종 충돌 guard 전 가상 입력까지만 계산했습니다. 실제 도달·정체 해소 효과는 시험하지 않았으므로 성공할 것이라고 주장하지 않습니다. <a href="evidence/cost_ranking_case.json">정확한 상태·비용·입력 근거</a> · <a href="findings_ko.txt">해석 전문</a></p>
<p>따라서 남은 실패를 응답 학습기의 한계나 MPPI 자체의 불가능성으로 단정할 수 없습니다. 이번 비교는 속도 의미와 후보 지원 범위를 바로잡는 것만으로 전체 제어가 안정화되지는 않으며, 제안분포와 점수식의 정합성도 따로 확인해야 한다는 결과입니다.</p>'''
p=R/'report.html';body=p.read_text(encoding='utf-8');anchor='<h2>실행별 원본</h2>';assert body.count(anchor)==1;body=body.replace(anchor,note+anchor);p.write_text(body,encoding='utf-8');print('INTERPRETATION_LINKED',f['t'],f['best_index'])
