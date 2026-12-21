"""Post-analysis editorial clarification; no frozen experiment code is changed."""
from pathlib import Path
import hashlib,json,html
from trace_io import np
HERE=Path(__file__).resolve().parent
def main():
    p=HERE/'report.html';body=p.read_text(encoding='utf-8');before=hashlib.sha256(p.read_bytes()).hexdigest()
    data=json.loads((HERE/'results/summary.json').read_text());s=data['trials'];pairs=[]
    noise_by_seed={};all_frames=[]
    for row in s:
        audit=json.loads((HERE/'results'/row['directory']/'selection_audit.json').read_text())
        all_frames.extend(audit['frames'])
        noise_by_seed.setdefault(row['seed'],set()).add(tuple(audit['frames'][0]['noise_hash']))
    assert all(len(hashes)==1 for hashes in noise_by_seed.values())
    assert len({next(iter(hashes)) for hashes in noise_by_seed.values()})==3,'Held-out seeds must have distinct initial Gaussian hashes'
    critic_blocked=sum(f['valid']>0 and f['status']==5 for f in all_frames)
    exposed=[f for f in all_frames if f['valid']>0 and f['status']!=5]
    data['critic_blocked_with_guard_valid_candidates']=critic_blocked
    data['selection_exposed_frames']=len(exposed)
    data['selection_exposed_different_mean_best']=sum(float(np.linalg.norm(np.array(f['final'][1])-f['final'][2]))>1e-4 for f in exposed)
    (HERE/'results/summary.json').write_text(json.dumps(data,indent=2),encoding='utf-8')
    for seed in [8141,8142,8143]:
        for mission in ['reverse_near','reverse_goal']:
            group={r['mode']:r for r in s if r['seed']==seed and r['mission']==mission}
            a,b=group['mean'],group['best']
            pairs.append(dict(seed=seed,mission=mission,mean_error=a['position_error_m'],best_error=b['position_error_m'],
                error_difference_best_minus_mean=b['position_error_m']-a['position_error_m'],mean_verdict=a['verdict'],best_verdict=b['verdict']))
    wins=sum(x['error_difference_best_minus_mean']<0 for x in pairs);diff=[x['error_difference_best_minus_mean'] for x in pairs]
    narrative=f'''<h2>차이를 어떻게 해석해야 하나</h2><p>같은 seed·같은 목표의 폐루프 결과 6쌍에서, 직접 후보 방식의 최종 위치 오차가 유효 후보 평균보다 작은 경우는 {wins}/6입니다. 오차 차이(직접−평균)의 중앙값은 {np.median(diff):+.3f}m, 범위는 [{min(diff):+.3f}, {max(diff):+.3f}]m입니다. 실패 종료 시점이 서로 다르므로 이 수치를 동일 시간의 추종 오차 차이나 우월성 검정으로 해석하지 않습니다. 두 목표를 공유하는 seed는 3개뿐이며 독립 시행 6개로 통계적 유의성을 주장하지 않습니다.</p>
<p>동기화 문제는 관측 ID·ACK·history/shift의 대응 검사로 확인한 구현 수정입니다. 비동기 v7과는 계산 횟수·공통 출력 보호까지 달라, v7 대비 도착률 차이를 동기화만의 성능 효과로 분리할 수 없습니다. 직접 후보의 유효성이 보이더라도 현재 비용·후보·Go2 저속 응답에서 일반적으로 안정적인 내비게이션을 달성했다는 뜻은 아닙니다.</p>
<p>표의 기존 MPPI 행에 표시한 유효 후보 0 비율은 같은 원 후보에 B/C의 마스크를 적용한 shadow 진단입니다. 기존 MPPI가 그 마스크로 후보를 배제하거나, 빈 집합 때문에 정지한 비율이 아닙니다. 기존 MPPI는 전체 후보 평균을 계속 사용합니다.</p>
<p>전체 변화율 위반 수와 총입력변동은 최종 강제 0 전환을 포함한 <strong>실제 200Hz 적용 입력</strong>으로 다시 계산했습니다. 종료 직전에 계산됐으나 다음 주행 구간에서 실행되지 않은 명령은 실제 입력 통계에서 제외했습니다. 원래 issued-command 집계도 <code>issued_*</code> 필드로 보존했습니다. <a href="results/executed_input_post_audit.json">후속 감사와 변경 이력</a>에서 두 집계를 대조할 수 있습니다.</p>'''
    marker='<h2>동기화에서 바꾼 규칙</h2>';assert body.count(marker)==1;body=body.replace(marker,narrative+marker)
    exposure_note=f'<p>추가로 유효 후보가 있어도 공통 critic 실패(status5) 때문에 세 방식 모두 0으로 차단된 프레임 {critic_blocked:,}개를 분리했습니다. 후보가 있고 critic 실패도 없어 선택 연산이 실제로 노출된 프레임은 {len(exposed):,}개입니다. 충돌 거부(status4)는 방법별로 달라질 수 있어 일괄 제외하지 않았습니다.</p>'
    body=body.replace('<h2>후보 부족의 위치</h2>',exposure_note+'<h2>후보 부족의 위치</h2>')
    old='유효 후보는 원래 Gaussian 샘플을 변형하지 않고 검사합니다.'
    new='유효 후보는 Nav2 원형 motion-model 단계 후의 기존 후보를 추가 투영·재샘플링 없이 검사합니다.'
    assert old in body;body=body.replace(old,new)
    body=body.replace('2µ 이상','2×10⁻⁶ 이상')
    sources='''<h2>계측 수정과 제외한 시도</h2><p>최초 비교의 여섯 번째 실행에서 Nav2 FollowPath가 새 작업 스레드로 재시작하며 thread-local 로그 번호가 초기화됐습니다. 고유 ACK 441개 중 후보 파일은 320개만 남아 121개 기록을 잃었습니다. 중복 제어 ACK가 아니라 파일명 충돌이었습니다. 기록 번호를 process-wide atomic으로 바꾸고 기존 파일의 덮어쓰기도 거부하도록 수정했습니다. 두 새 스레드의 서로 다른 payload 보존·기존 파일 보호 검사는 통과하고, 구형 번호 mutation은 실패했습니다.</p><p>일관된 최종 계측을 위해 앞선 6회를 전부 최종 통계에서 제외하고, 21개 조건 모두 같은 수정 이미지로 다시 실행했습니다. 이전 5회는 당시 검증이 완료됐더라도 선택적으로 포함하지 않았습니다. 제어 수학·비용·후보·제약·seed 일정은 유지했습니다. <a href="work/trace_overwrite_root_cause.json">손실 원인</a> · <a href="work/trace_record_fix_checks.json">수정 경계 검사</a> · <a href="work/measurement_before_trace_fix/index.json">앞선 6회 원본 목록과 결과</a>. 이미 덮어쓴 121개 후보 원본은 복구되지 않았으며, 남아 있는 자료를 그대로 보존했습니다.</p><h2>직접 확인한 구현 출처</h2><p><a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_costmap_2d/src/costmap_2d_ros.cpp#L477-L527">Nav2 1.3.14 costmap 벽시계 갱신·발행 조건</a> · <a href="https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/src/optimizer.cpp">원형 MPPI 비용·제약·warm-start</a> · <a href="evidence/nav2_sync_selection.patch">원본 대비 변경 patch</a> · <a href="evidence/sdk_sources.json">설치된 Isaac Sim·Go2 policy 정의와 SHA256</a> · <a href="work/implementation_review_ko.txt">독립 구현 검토</a>. 개발 성공/실패와 초기화·빌드 오류는 본시험 통계에서 제외해 보존했습니다.</p>'''
    body=body.replace('</html>',sources+'</html>');p.write_text(body,encoding='utf-8')
    noise_record={str(seed):list(next(iter(hashes))) for seed,hashes in noise_by_seed.items()}
    (HERE/'results/seed_noise_audit.json').write_text(json.dumps(dict(same_seed_matches=True,three_seeds_are_distinct=True,initial_hashes=noise_record),indent=2),encoding='utf-8')
    (HERE/'results/paired_closed_loop_comparison.json').write_text(json.dumps(pairs,indent=2),encoding='utf-8')
    out=dict(scope='report and post-analysis only; frozen controller/image/constraints/seed schedule unchanged',
        generator_report_sha256=before,final_report_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        edits=['Pair final errors without treating failed termination times as equal-time performance',
               'Clarify A empty-mask rate is a shadow diagnostic',
               'Clarify candidates are post-original-motion-model, with no additional projection',
               'Explain actual applied-input post audit and terminal transition',
               'Add primary source links and independent review evidence'])
    (HERE/'results/report_editorial_revision.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
    print('REPORT_FINALIZED',wins,'of6 lower final errors; no equal-time causal claim')
if __name__=='__main__':main()
