from pathlib import Path
import csv,json,collections
out = Path(__file__).resolve().parents[2] / "projects/isaac_go2_deepc/step_v20"
rows=list(csv.DictReader((out/'trials.csv').open(encoding='utf-8-sig')))
other={r['id']:r for r in csv.DictReader((out/'audit.csv').open(encoding='utf-8-sig'))}
def sub(dr='',hs=None,v=.5,yaw=0):
 return [r for r in rows if (not dr or r['direction']==dr) and (hs is None or int(r['cm']) in hs) and (v==None or float(r['v_cmd'])==v) and (yaw==None or int(r['yaw_deg'])==yaw)]
def span(rs,col,n=1):
 arr=[float(r.get(col,other[r['id']].get(col))) for r in rs]
 a,b=map(lambda x:('%.*f'%(n,x)),[min(arr),max(arr)])
 return a if a==b else a+'~'+b
def count(rs,field='status',value='pass'):
 return str(sum(r[field]==value for r in rs))+'/'+str(len(rs))
def near(rs):
 return str(sum(float(r['head_gap_mm'])<=1 for r in rs))+'/'+str(len(rs))
def heading(txt):return '\n## '+txt+'\n'
d7=sub('down',[7]);d8=sub('down',[8]);d15=sub('down',[15]);up=sub('up',range(1,16));flat=sub('up',[0])
report=[f"""# Go2 평지 정책의 단일 턱 통과 시험

2026-12-14 · Isaac Sim 6.2.0 · CPU PhysX 200 Hz · NVIDIA go2_flat_terrain · 총 {len(rows)}회

**정면 진입, 전진 속도 명령 0.5m/s**에서 1~15cm 오르기 {len(up)}회를 모두 실패했다. 하강은 7cm에서 5회 모두 머리가 바닥에 닿지 않았고, 8cm에서는 5회 중 4회 머리 하단의 충돌 형상이 지면과 겹쳤다. 단일 턱의 물리 궤적으로 얻은 결과이며, 연속 계단이나 실물 Go2 EDU에 적용할 수 있는 허용 높이를 뜻하지 않는다.

## 먼저 확인된 평지 이동 문제

평지에서 속도 명령을 준 뒤 첫 0.4초를 제외한 전진 구간을 조사했다. 5회 동안 몸통은 각각 {span(flat,'flat_dx_m',2)}m 전진했다. 네 발의 구형 충돌체 최하단과 바닥 간격은 전체 {sum(int(other[r['id']]['flat_frames']) for r in flat):,}개 물리 프레임 중 {sum(int(other[r['id']]['all_four_under_1mm']) for r in flat):,}개 프레임에서 네 발 모두 1mm 미만이었다. 바닥 위로 가장 높이 들린 발도 최대 {max(float(other[r['id']]['flat_peak_mm']) for r in flat):.3f}mm였다. 이 조건에서 로봇은 발을 거의 들지 않은 채 바닥을 미끄러지듯 이동했다.

비교를 위해 기존 v19의 room9871_piece_refit_room_baseline에서도 1.5초간 평면 변위가 가장 큰 구간을 확인했다. 0번부터 시작하는 프레임 5807~6107에서 몸통이 44.3cm 이동하는 동안 네 발 모두 바닥과 1mm 이내였다. 두 실험 모두 위치 변화만으로 정상 보행을 판단하기 어렵다. 정책 학습, 로봇 모델, 재질, 구동기 또는 실행 설정 중 무엇이 원인인지는 분리하지 않았다.

## 정면 진입 결과 · 0.5m/s

통과, 근접, 추가 기준은 각 조건의 전체 시행 중 해당 횟수를 나타낸다. 출발 거리를 바꿨으며 독립적인 무작위 표본으로 수집하지 않았다. '근접'은 머리 하단의 구형 충돌체와 지형 간격이 1mm 이내가 된 경우다. '추가 기준'은 통과 후 정지에 성공하고, 머리 하단 간격이 계속 1mm를 초과하며, 몸통 횡이탈이 25cm 이하인 경우다. 두 추가 기준은 궤적 확인 뒤 도입한 진단용 기준이다. 다른 부위의 무접촉이나 안전을 보장하지 않는다.

|방향|턱 cm|통과 후 정지|머리 근접|추가 기준 충족|머리 최소 간격 mm|최대 횡이탈 cm|최대 기울기 °|
|---|---:|---:|---:|---:|---:|---:|---:|"""]
for dr,nm in [('up','오르기'),('down','내리기')]:
 for h in range(0,16):
  rs=sub(dr,[h])
  if rs:report.append(f"|{nm if h else '평지'}|{h}|{count(rs)}|{near(rs)}|{count(rs,'straight','1')}|{span(rs,'head_gap_mm',2)}|{span(rs,'y_max_cm')}|{span(rs,'tilt_max_deg')}|")
report.append(f"""
- 7cm 하강에서 머리 최소 간격은 {span(d7,'head_gap_mm')}mm였다. 8cm에서는 {span(d8,'head_gap_mm',3)}mm였고 1mm 이내에 머문 누적 시간은 {span(d8,'head_near_ms',0)}ms였다. 음수는 시뮬레이터에서 충돌 형상이 미세하게 겹친 값이다. 접촉 힘이나 충격량은 기록하지 않았다.
- 15cm 하강에서는 {count(d15)}회 통과 후 정지했지만 최대 횡이탈은 {span(d15,'y_max_cm')}cm, 출발 축 기준 최대 방향각은 {span(d15,'yaw_peak_deg')}°였다.
- 0.5m/s에서 두 출발 거리에서 1~15cm 오르기가 모두 막혀 나머지 반복은 경계 높이에 집중했다. 92·100cm 출발에서 1cm 간격으로 1~15cm를 전수 조사했고 평지, 1cm 오르기, 6·7·8·15cm 내리기에 96·104·108cm 출발을 추가했다.

## 속도와 방향을 바꾼 보조 시험

아래 각 칸은 정면 오르기에서 네 발이 넘어가 정지한 횟수다. —는 미측정이다. 표의 속도는 목표 명령이고 실제 진입 속도와 다르다.

|명령 m/s|1cm|2cm|3cm|4cm|5cm|6cm|8cm|10cm|12cm|15cm|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|""")
for v in [.3,.5,.7,1.,1.5]:
 report.append('|'+str(v)+'|'+'|'.join(count(rs) if (rs:=sub('up',[h],v)) else '—' for h in [1,2,3,4,5,6,8,10,12,15])+'|')
passed=[r for r in sub('up',range(1,16),None) if r['status']=='pass']
report.append(f"""
전진 속도를 높여 통과한 정면 오르기 {len(passed)}건 중 머리 하단이 지형에 1mm 이내로 근접한 횟수는 {sum(float(r['head_gap_mm'])<=1 for r in passed)}회였다. 1.5m/s 명령의 3cm 오르기 중 출발 거리 100cm 사례는 옆으로 84.7cm 벗어났다. 속도를 높여 걸림을 해결했다고 보기 어렵다.

명령 0.5m/s, 출발 거리 1m에서 좌우로 10°씩 틀어 각 조건을 1회씩 확인했다. 7cm에서는 +10°로 진입할 때 머리 하단이 지면과 겹쳤다. 이 경우 횡이동 일부는 진입 각도에서 비롯되므로 측면 편차를 정면 결과와 직접 비교하지 않는다.

|방향|턱 cm|초기 방향 °|통과 후 정지|머리 최소 간격 mm|
|---|---:|---:|---:|---:|""")
for r in rows:
 if int(r['yaw_deg']):
  report.append('|%s|%s|%s|%s|%.4f|'%('오르기' if r['direction']=='up' else '내리기',r['cm'],r['yaw_deg'],'성공' if r['status']=='pass' else '실패',float(r['head_gap_mm'])))
report.append("""
추가 하강 시험은 0.3·0.7·1.0·1.5m/s 명령에서 1·3·5cm를 각 1회 측정했다. 시뮬레이터 한계 확인용으로 0.5m/s, 출발 거리 1m에서 더 높은 낙차도 각각 1회 확인했다. 18·21·27cm에서는 머리가 지면에 근접한 상태로 방향이 100° 이상 틀어졌고 24cm는 통과하지 못했다. 30·33·36·40·45·50cm에서는 몸통이 60° 이상 기울었다. 높이별 성공이 단조롭지 않아 단 한 번 통과한 최대 낙차를 한계로 채택하지 않았다.

## 시험 방법과 판정

- 별도 학습, Nav2, MPPI, 카메라, 지형 입력, 실물 연결 없이 기존 로봇과 정책을 매회 초기화했다. 속도는 로봇 기준 전진 명령이며 측방 및 회전 명령은 0이다. 초기 위치는 지면 위 50cm, 출발 거리는 자세 안정화 전 몸통 원점과 모서리 사이의 수평 거리다.
- 기존 실험과 같은 GroundPlane과 단단한 직육면체를 사용했다. 상판은 길이 6m, 폭 3.8m이고 시작 모서리는 x=0, 끝은 x=6m다. 높이마다 별도 레인을 사용했다. PhysX 수직 광선으로 양쪽 모서리 전후 1cm의 표면 높이를 확인했다. 재질과 마찰은 기본 설정을 사용했고 별도 변화는 주지 않았다.
- 2초 안정 후 몸통 원점이 턱 너머 55cm에 도달하거나 (출발 거리 + 0.55m) ÷ 명령 속도 + 3초가 지나면 정지 명령을 1.5초간 보냈다. 기울기가 90°를 넘거나 횡이탈이 1.4m를 넘으면 전진을 조기 종료했다. 전진 종료 뒤 관성으로 넘어간 사례도 포함한다.
- 통과 후 정지는 마지막 0.5초 동안 네 발 구 전체가 모서리를 넘어가 있고, 각 발이 최소 한 번 목표 지면에서 15mm 이내이며, 몸통 기울기 10° 이하, 최종 위치 대비 평면 이동 5cm 이하, 초기 안정 자세와의 지상고 차이 5.5cm 이내일 때로 정했다. 전진 이후 60° 이상 기울거나 발 중심이 레인 중심에서 1.85m 이상 벗어나면 제외했다. 각 발의 위치 조건은 동시 접촉이나 지지력 측정을 의미하지 않는다.
- 매 5ms 기록된 물리 링크에서 발 중심은 각 발 로컬 x축으로 −2mm만큼 이동했고 반지름은 22mm다. 머리 하단은 Head_lower 중심 반지름 47mm 구다. 구 중심과 바닥 또는 턱 사이의 최단거리에서 반지름을 뺐다. 별도 계산에서 자세의 회전행렬과 직육면체의 최근접점을 사용해 발 통과 여유와 머리 간격을 교차 확인했다.
- 수치 범위는 측정한 최솟값과 최댓값이다. 초기 자세, 시뮬레이터, 마찰, 정책과 단일 턱 조건에 국한된다. 실물 성능이나 실제 충격의 크기를 추정하지 않았다.

## 해석과 다음 점검

이번 결과는 기존 실행 환경에서 단일 턱을 넘은 기록이다. 먼저 같은 평지 정책과 로봇으로 기본 예제와 현재 실행기의 관절 움직임, 발별 접지와 미끄럼을 비교하는 것이 좋다. 그 차이를 확인한 뒤 정상 보행이 재현되는 조건에서 턱 높이 시험을 다시 진행해야 한다.

## 기록

- [시행별 결과](trials.csv) · status는 pass 통과 후 정지, blocked 발 미통과, tip 과도한 기울기, unstable 정지 불안정, lateral 레인 이탈이다. straight는 위의 추가 기준이다. first_400ms_mps는 전진 첫 0.4초의 세계 x축 평균 속도다.
- [머리 간격과 평지 검증](audit.csv) · head_near_ms는 1mm 이하, head_overlap_ms는 0mm 이하인 표본 수를 시간으로 환산했다.
- [실행 조건](executed.json) · 각 행은 방향, 높이(cm), 속도 명령(cm/s), 출발 거리(cm), 초기 방향(°) 순이다. 평지는 up과 높이 0으로 표시했다.
- [충돌 형상과 높이 측정값](physics.json) · [원본 물리 궤적](raw/) · 각 파일의 links는 시간 × 19개 링크 × 7개 값(x,y,z,qx,qy,qz,qw) 순이며 stop은 정지 명령 첫 프레임의 0 기준 인덱스다. 같은 이름의 CSV 시행 ID로 연결할 수 있다.
""")
(out/'report.md').write_text('\n'.join(report),encoding='utf-8')
