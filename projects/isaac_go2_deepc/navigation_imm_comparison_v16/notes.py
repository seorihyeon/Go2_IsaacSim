"""Produce the local guide, without touching other project directories."""
from report import *
def guide():
    msg=['Go2 다중 ARX + IMM과 두 기존 예측기의 MPPI 비교  ·  2026-12-12','보고서  '+(R/'report.html').as_posix(),
         '정체 전환 평가 65건, 주행 3목표 × 3 seed × 3모델. Isaac Sim의 Go2 평지 보행 정책을 사용했다.',
         '모델 | 진입 정확도 | 탈출 정확도 | 도달·정지 | 최종 25 cm | 몸통 정체 | 단독 예측 중앙값 | MPPI 중앙값']
    for n in N:
        z=summary(n)
        msg.append(' | '.join([names[n],pct(E[n]['entry']['accuracy']),pct(E[n]['exit']['accuracy']),ratio(n,'operational_success'),ratio(n,'strict25'),str(z['body_stall_s'])+'초',ms(T[n]['median'])+' ms',ms(z['core']['med'])+' ms']))
    msg+=['IMM은 뒤 0.45 m에서 세 번 모두 정체로 중단됐다. 모드 전이 확률과 혼합 후의 예상 이동을 재검토할 필요가 있다.',
          '실물 EDU의 성공률이나 실시간 제어 주기를 검증한 시험은 아니다.']
    txt='\n'.join(msg)+'\n'
    (R/'README_ko.txt').write_text(txt+"""
보고서에서 seed를 바꾸면 목표 거리의 시간 변화를 볼 수 있다. 27회 결과를 펼치면 주행별 GIF, 명령, 검증 기록이 열린다.

REPRODUCE_ko.md                재현 절차와 조건
imm.py · fit_imm.py             필터와 계수 학습
instrumented/imm.hpp           배포한 C++ 필터
instrumented/command_core.hpp   후보별 3초 예측
protocol.json                  주행 계획, 이미지, 소스 해시
data_protocol.json             새 명령, 판정 기준, 전환 예정 시점
data/                          개방루프 원시 데이터
results/events.csv             전환별 판정과 시점
results/event_summary.json     혼동행렬과 정확도
results/imm_modes.csv          예측 시점별 모드 확률
results/mode_diagnostic.csv    혼합 후 가장 느린 구간의 모드 분석
results/trials.csv             주행별 오차, 도달, 정체 시간과 계산 시간
results/applied_windows.csv    실제 주행 명령을 재생한 3초 구간
results/paired_time.csv        동일 후보의 순차 예측 시간
results/envelope_details.json  충돌 형상 경계 이탈 분석
evidence/                      설계 대조, 검증 기록 및 보고서 화면
delivery_manifest.json         보관 파일의 SHA-256
""",encoding='utf-8-sig')
    print(txt)
if __name__=='__main__':guide()
