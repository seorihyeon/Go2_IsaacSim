Go2 MPPI 후보·가중평균 정체 원인 진단
2026-12-11 / D:\IsaacSim\projects\isaac_go2_deepc\navigation_mppi_diagnosis_v7

report.html과 findings_ko.txt를 먼저 보십시오.
실제로후진할수있는원후보가있는데평균출력이정체하는국소사례를확인했습니다.
평균단독원인으로일반화하지않고,비용·가속도모델·SG·시뮬레이터시간동기화를분리했습니다.

실행범위
- 진단12회:뒤0.45/0.9m x existing/reverse/preference x2반복.
-4755 optimizer호출의2000후보전체=951만경로를float배열로보존.
- 같은6개정체상태의실제후속/고정SG후평균/원후보3분기=18회.
- 사후보완:같은6상태전체의제약후·SG전평균6회. 원18회와별도프로토콜.
- 계측예비주행1회는최종12회에서제외.
- 실물로봇접근없음. 부모navigation_reverse_v6전체보존.

실험조건
v6의27충돌체,고정bounds x[-.53,.38],y[-.37,.39]m,각측3cm패딩/방배치동일.
전진.30,후진.15,횡.20m/s,평면크기.30m/s,회전.70rad/s.
native PhysX CPU/제공Go2 RL정책,물리200Hz/외부관측10Hz,참값위치/무잡음scene raycast.
Navfn+MPPI Omni,후보2000,30x.1초,temperature.1,gamma.015,기존잡음재사용설정유지.
ROS제어루프가WallRate로돌고물리는계산동안대기해,같은관측에서여러optimizer호출이있음.
실시간·실물SPORT성능으로해석하지마십시오.

계측
upstream/:설치버전1.3.14 공개원본7cpp와optimizer/utils헤더.
instrumented/:원본계산식을유지하고복사기록을삽입한코드. 원문line삭제/변경없음을검사.
trace_sink.hpp:후보/critic별비용/gamma/총비용/softmax/가중합/제약/SG/history/실행/warmstart기록.
실제반환은shift_control_sequence=true에서index1입니다. index0으로분석하지않았습니다.
state.cvx는가속도제약후지만절대속도상한은평균후단계에서적용됩니다.
따라서강한첫입력/1초제약유효prefix/전체horizon유효성을별도집계합니다.

자료
results/diag*/trace.csv,physics_trace.csv,link_transforms.npz,scene,scan,영상,verification.json.
results/diag*_optimizer/cycle_*.bin.gz:매호출의전체후보행렬과비용·가중치·평균전후.
trace_io.py로binary를읽고독립softmax/가중합/제약/SG/반환index를재계산합니다.
results/diag*/optimizer_analysis.json:원계측후보분석.
results/diag*/command_row_selection.json:최종분기선정의정본. 반복명령사용의모든행보존.
원analyzer의마지막행편의필드덮어쓰기를별도선정단계에서수정했으며원동결소스는보존.
results/branch_spec_*.json:원본명령prefix와실제재생할명령. 결과보고재선정하지않음.
results/replay*/:각새native프로세스의200Hz물리/19링크pose와분기검증.
protocol.json:원래12회및18분기설계/49핵심파일동결.
branch_extension_protocol.json:SG분리6회보완과그코드해시/단계변화량.
results/study_summary.json,release_audit.json,delivery_manifest.json:집계/감사/전체해시.

분기판정
최종통과는prefix재현·source별actual후속1초재현·형상겹침0·전도0·전신범위초과0,
2초정지최대<=5cm·1초후방순이동>2.5cm를모두요구합니다.
24회에서prefix링크pose/속도는기록정밀도에서오차0,actual6회의후속1초도오차0이었습니다.
후보3/6통과,나머지명령군각0/6. 작은이동/정지실패도연속수치로표시합니다.
1초초기응답검사이며4초지속속도·목표도착검증과다릅니다.

재현
Docker Desktop,C:/isaacsim-6.2.0,NVIDIA policy assets가필요합니다.
이미지isaac-go2-trace:v7는v6위에1.3.14 MPPI본체의계측복사본을컴파일합니다.
전용컨테이너isaac-go2-trace-v7,127.0.0.1:8885,ROS_DOMAIN_ID81.
python instrument.py -> docker build -t isaac-go2-trace:v7 .
설정/소스가그대로일때python batch.py는검증된기존12회를보존합니다.
새개발실행:python pipeline.py --label pilot_new --mode reverse --scenario baseline --mission reverse_near
python analyze_all.py는후보수학검사후정본행선정을항상재생성합니다.
python prepare_branches.py는원18분기명세를만드는단계입니다. 이미보존된명세를다시만들필요없음.
python run_branch_batch.py는검증된24분기를보존합니다.
추가6회명세는이미보존되어prepare_unfiltered_branches.py를다시실행할필요없습니다.
python build_report.py -> python verify_release.py -> python publish_manifest.py.
실험배열을전부보존해원시자료용량이크며,정확한용량은delivery_manifest.json의total_bytes참고.
