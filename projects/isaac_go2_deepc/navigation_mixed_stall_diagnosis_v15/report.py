from study import *
def read(f):return list(csv.DictReader((out/(f+'.csv')).open(encoding='utf-8-sig')))
def one(rr,**kw):
    a=[x for x in rr if all(x[k]==str(v) for k,v in kw.items())]
    assert len(a)==1,kw
    return a[0]
def table(cols,rows):
    return '<div class="wrap"><table><thead><tr>'+''.join('<th>'+x+'</th>' for x in cols.split('|'))+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(v)+'</td>' for v in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def cm(x):return f'{float(x)*100:.2f}'
def pct(x):return f'{float(x)*100:.1f}%' if x else '—'
def modelname(n):return dict(arx='ARX',poly='Polynomial ARX',piece='Piecewise ARX',mlp='MLP 4471',mlp2='MLP 4472')[n]
mnames=[*models,'mlp2']
stages=['base','plus','swap'];stage_labels=['기존','명령 보강','진입 이력 교체']
labels=['기존 57개','몸통 0.6초','몸통 1.8초','몸통과 발 0.6초']
pair=read('matched_paths');fr=read('forecast');res=read('history_reset');probes=read('probes');prior=read('prior_speed')
def fr1(n,stage,g,method='recursive'):
    return one(fr,stage=stage,model=n,group=g,band='all',method=method)
def hit(r):return f"{r['tp']}/{int(r['tp'])+int(r['fn'])}"
def fp(r):return f"{r['fp']}/{int(r['fp'])+int(r['tn'])}"
def probe(kind,group,level='base'):return one(probes,group=group,input=kind,training=level)
def cell(z):return f"{hit(z)} · {fp(z)}"
def bars(vals):
    return ''.join(f'<span class="band"><i style="width:{float(x)/.44*100:.4f}%"></i><b>{float(x)*1000:.2f}</b></span>' for x in vals)
def val(n,stage,g):return cm(fr1(n,stage,g)['stall_xy3'])
def group_table(g):
    return table('모델|기존 오차 cm|명령 보강 cm|이력 교체 cm|기존 적중|보강 적중|교체 적중',[[modelname(n)]+[val(n,s,g) for s in stages]+[hit(fr1(n,s,g)) for s in stages] for n in mnames])
def analysis(g):
    return table('모델|학습 자료|오차 중앙 cm|이동만 cm|정체 적중|비정체 오경보',[[modelname(n),l,cm(a['xy3']),cm(a['moving_xy3']),hit(a),fp(a)] for n in mnames for s,l in zip(stages,stage_labels) for a in [fr1(n,s,g)]])
def ablate(g):
    return table('분류기 입력|기존 적중 · 오경보|보강 적중 · 오경보|기존 균형 정확도|보강 균형 정확도',[[lab,cell(a),cell(b),pct(a['balanced']),pct(b['balanced'])] for kind,lab in zip(['commands','57','body','long','feet'],['미래 명령만']+labels) for a,b in [(probe(kind,g),probe(kind,g,'plus'))]])
def reset(n,k):return one(res,model=n,stage='base',reset=k)
def file(f):return (R/'evidence'/f).read_text(encoding='utf-8')
rows=[]
for i in range(5):
    a=[r for r in pair if r['seed']==str(37100+i)]
    rows.append([a[0]['seed'],' / '.join('%.4f'%float(a[0][k]) for k in ['vx','vy','wz'])]+[bars([x['actual_m']]) for x in a])
page=f"""<!doctype html><html lang=ko><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>Go2 혼합 명령 정체 원인</title>
<style>
*{{box-sizing:border-box}}body{{margin:0;background:#f3f6f8;color:#163045;word-break:keep-all;font:16px/1.72 'Malgun Gothic',sans-serif}}header{{background:#113047;color:white;border-bottom:5px solid #39baa2}}main,header>div{{max-width:1080px;margin:auto;padding:20px}}header>div{{padding:35px 24px}}h1{{font-size:clamp(25px,4vw,38px);letter-spacing:-1.5px;line-height:1.3;margin:8px 0}}header small{{color:#92e4d9}}section{{background:white;padding:25px 30px;border:1px solid #d9e2e9;border-radius:12px;margin:0 0 20px}}h2{{font-size:22px;margin:0 0 10px}}h3{{font-size:17px}}strong{{color:#00746c}}.wrap{{overflow:auto}}table{{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums;white-space:nowrap;font-size:14px}}th,td{{padding:9px;text-align:right;border-bottom:1px solid #dae4ed}}td:first-child,th:first-child{{text-align:left}}th{{background:#edf3f7}}.band{{background:#f4f8fb;position:relative;display:block;min-width:100px}}.band i{{position:absolute;left:0;top:0;bottom:0;background:#ace1d9}}.band b{{position:relative;padding:3px 7px}}.note{{color:#556c82;font-size:14px}}summary{{cursor:pointer;color:#0e6374;font-weight:bold;margin:14px 0}}.key{{padding:16px 20px;background:#edf8f6;border-left:4px solid #159283}}a{{color:#126480}}@media(max-width:650px){{main{{padding:8px}}section{{padding:16px}}}}</style>
<header><div><small>GO2　 /　 ISAAC SIM　 /　 진단 15　 ·　 2026.12.12</small><h1>같은 후진 명령에서 왜 한 번은 움직이고 한 번은 멈췄나</h1>기존 주행 36회 재분석과 새 물리 실험 51회</div></header>
<main><section><h2>01　명령은 같고 진입 동작이 다른 경우</h2>
<p class="key">기준 명령을 똑같이 유지한 마지막 3초 동안, 정지에서 출발하면 <strong>404.58mm</strong> 이동했다. 실패 주행의 앞부분을 재생한 뒤에는 <strong>0.08mm</strong>, 강한 후진·회전 뒤에는 <strong>0.03mm</strong> 이동했다.</p>
{table('조건|전후 · 좌우 · 회전 명령|정지 출발 mm|실패 이력 mm|강한 회전 이력 mm',rows)}
<p>각 행에서 마지막 6.5초 동안 세 축의 명령이 완전히 같았다. 전후·좌우는 m/s, 회전은 rad/s다. 실패 이력은 9142의 뒤 0.45m 주행에서 적용된 초기 5초 명령이다. 강한 회전은 5초 동안 [−0.145, −0.10, −0.65]를 향해 명령을 바꾼 경우다. 목표 명령은 실패 정체 구간의 평균과 주변 4종이다.</p>
<p>정지 출발은 5개 모두 이동했고 강한 회전 이력은 5개 모두 정체했다. 실패 이력은 2개 정체, 3개 이동이었다. 최종 3초가 시작되기 전 0.6초의 평균 속력도 이미 두 그룹으로 갈렸다. 명령만으로 상태를 정할 수 없지만, 이 사례에서 몸통 관측으로 구별할 단서는 있었다.</p>
<p class="note">동일 명령에서 진입 경로에 따라 응답이 달라지는 현상을 확인했다. 보행 정책 내부, 관절 제어 및 접촉 물리의 기여도는 분리하지 않았다. 각 조합 1회이고 실제 EDU 정책 검증은 포함하지 않는다.</p></section>
<section><h2>02　학습 데이터에서 빠진 조합</h2>
<p>가까운 후진 정체의 중심 [−0.1374, −0.0828, −0.0673]에서 세 축의 허용 폭을 각각 ±0.01m/s, ±0.025m/s, ±0.06rad/s로 둔 사후 진단이다. 기존 13,220개 학습 창 중 첫 명령부터 이 범위 안인 창이 0개였다. 허용 폭을 두 배로 늘려도 3초 내내 범위에 머문 18개는 한 에피소드의 이동 사례였다.</p>
<p>1차 보강은 16개 에피소드에서 4,032개 창을 더했다. 3초 내내 가까운 638개는 전부 이동했다. 2차 대조에서는 별도 8개 에피소드로 학습 창 240개를 교체했다. 각 창의 과거 6개와 미래 30개 명령을 그대로 유지했다. 정체 창은 이 240개 중 0개에서 150개로 늘었다. 나머지 90개는 이동했다.</p>
<h3>원래 실패한 뒤 0.45m 구간</h3>{group_table('near')}
<p class="note">실제 정체 100개 창의 3초 위치 오차 중앙값과 적중 수다. 창이 겹치며 같은 한 번의 실패에서 나온 값이다. MLP 숫자는 학습 초기값이다. 4471은 기존 실험의 초기값이다.</p>
{file('training.txt')}
<details><summary>동일 명령 15회에서의 정체 7건</summary>{group_table('pairs')}</details>
<details><summary>원래 뒤 0.90m 주행의 정체 8개 창</summary>{group_table('far')}</details>
<details><summary>새 평가 12회와 이전 평가 12회의 일반화</summary><p>새 평가 12회는 독립 목표 명령 6종에 두 진입 방식을 적용했다. 표는 모두 실제 위치 기준이며 이동은 3초 순변위 6cm 이상이고 평균 속력 0.03m/s 초과인 구간이다.</p>{analysis('test')}<p>이전 v14의 새 명령 12회</p>{analysis('fresh')}</details></section>
<section><h2>03　한 단계 오차와 반복 예측의 영향</h2>
<p>원래 뒤 0.45m 주행의 11~14초 구간에서 실제 몸통 순변위는 0.12mm였다. 모델 입력 이력을 얼마나 자주 실측으로 되돌리는지 바꾸면서 예측 속도를 적분했다. 누적 위치 자체는 되돌리지 않았다.</p>
{table('모델|첫 예측 속력 cm/s|매 단계 실측|0.5초마다 실측|1초마다 실측|3초 연속 예측',[[modelname(n),cm(reset(n,1)['v0'])]+[cm(reset(n,k)['error3'])+' cm' for k in (1,5,10,30)] for n in models])}
<p>ARX와 Polynomial은 실측 이력을 매 단계 넣으면 가까운 후진 정체 100개 중 91개와 67개를 맞혔다. Piecewise와 MLP 4471은 둘 다 0개였다. 첫 예측부터 이동 속력이 과대했고, 예측값을 되먹일 때 오차가 더 커졌다. 미래 실측을 넣는 조건은 원인 확인용이다.</p></section>
<section><h2>04　지금 입력에서 정체 여부를 읽을 수 있는가</h2>
<p>같은 32·32 은닉층의 MLP를 3초 정체 여부를 직접 분류하도록 별도 학습했다. 57개 입력은 기존과 같이 과거 6단계의 몸통과 명령, 다음 명령 하나다. 나머지는 30개 후보 명령을 미리 주며, 몸통 이력 길이나 발 위치를 바꾼다. 발은 몸통 기준 네 발의 상대 위치다. 미래 몸통과 발은 입력에 없다.</p>
<h3>새 평가 12회</h3>{ablate('test')}
<p class="note">적중은 정체 중 맞힌 수, 오경보는 비정체 중 정체로 잘못 분류한 수다. 균형 정확도는 정체와 비정체 각각의 적중률 평균이다. 3개 학습 초기값의 예측 확률 평균을 0.5에서 판정했다. 이력 길이 비교를 위해 모든 분류기에 같은 시점만 썼다.</p>
{file('observation.txt')}
<details><summary>기존 실패 주행과 추가 명령 대조</summary><h3>뒤 0.45m</h3>{ablate('near')}<h3>뒤 0.90m</h3>{ablate('far')}<h3>동일 명령 15회</h3>{ablate('pairs')}<h3>v14의 별도 명령 12회</h3>{ablate('fresh')}</details>
</section><section><h2>해석과 적용 범위</h2>{file('conclusion.txt')}
<p>정체 판정은 3초간 평면 명령 크기 0.03m/s 이상인 표본이 80% 이상일 때, 평균 평면 속력 0.01m/s 미만이면서 시작점에서 최대 이탈이 2cm 미만인 경우다. v14 전체 36회에서 해당 명령 조건을 통과한 728개 창 중 정체 108개는 모두 선형 ARX가 제어한 두 주행에서 나왔다. 네 모델이 이 기록을 재생할 때 모두 놓쳤다. 네 제어기가 모두 멈췄다는 뜻은 아니다.</p>
<p>이 진단에서는 학습된 예측기를 오프라인에서 비교했다. MPPI 폐루프와 실물 주행을 재실행하지 않았다. 보행 정책이나 기존 제어기의 수정도 없다.</p>
<p>{'　'.join(f'<a href="results/{f}">{label}</a>' for f,label in [('matched_paths.csv','진입 대조'),('coverage.csv','학습 분포'),('forecast.csv','예측 집계'),('history_reset.csv','이력 복원'),('probes.csv','입력 비교'),('probe_seeds.csv','초기값별'),('prior_speed.csv','진입 속도별'),('physical_check.json','원자료 검증')])}　<a href="README_ko.md">분석 절차</a></p></section></main></html>"""
(R/'report.html').write_text(page,encoding='utf8')
