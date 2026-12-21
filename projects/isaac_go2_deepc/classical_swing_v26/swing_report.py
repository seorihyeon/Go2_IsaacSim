"""Reuse the archived v24 trajectory renderer with the swing profiles controls."""

import json, sys
from statistics import mean
from swing_stats import build, ROOT, V24, LABELS, PROFILES, FOLDERS, v24
import importlib.util
from profiles_view import plot

spec = importlib.util.spec_from_file_location("replay_v24", V24 / "report.py")
replay = importlib.util.module_from_spec(spec)
spec.loader.exec_module(replay)


def template():
    source = (V24 / "template.html").read_text(encoding="utf-8-sig")

    def replace(start, end, block):
        nonlocal source
        a = source.index(start)
        b = source.index(end, a)
        source = source[:a] + block + "\n" + source[b:]

    replace(
        "<header>",
        '<section class="card pad">',
        """<header><div><small>GO2　/　ISAAC SIM　·　26</small><h1>스윙 궤적에 따른 턱 오르기</h1>
<p class="sub">발 들기 12 cm　·　정면 0.50 m/s 명령　·　주기 0.40 s　·　PhysX 200 Hz</p></div>
<div class="group"><button id="baseline">기존 곡선</button><button id="best">5/5 최고 기록</button></div></header>
<div class="top"><div><b id="winner"></b><div class="sub">연속 기록은 1 cm부터 첫 실패 직전까지</div></div>
<div>연속 5/5　<span class="num" id="baselineMax"></span></div><div>5/5 최고　<span class="num" id="winnerMax"></span></div><div>한 번 이상 성공　<span class="num" id="anyMax"></span></div></div>""",
    )
    replace(
        "<footer>",
        "<b>판정 방법</b>",
        """<section class="card pad"><h2>설정한 궤적과 평지에서 측정한 움직임</h2>
<div class="overflow"><table id="metrics"></table></div>
<p class="sub">앞·뒷발 높이는 평지 주행 1.60~3.20초 구간의 보행 주기별 발 하단 최고점을 좌우 및 배치 거리별로 평균한 값입니다. 속도는 같은 구간의 몸통 전진 속도입니다. 10 cm 유지 시간은 한 주기 동안 뒷발 하단이 바닥에서 10 cm 이상인 평균 시간입니다. 각 행의 턱 기록은 위에서 선택한 판정 기준을 따릅니다.</p></section>
<footer>""",
    )
    replace(
        "const names=",
        "const distances=",
        """const names=Object.fromEntries(limits.map(a=>[a.m,a.label]));""",
    )
    replace(
        " for(const [id,b]",
        " const heights=",
        """ for(const [id,b] of [['total',!strict],['tight',strict]])$(id).classList.toggle('on',b);
 const k=Number(strict),currentRow=limits.find(a=>a.m===model);
 const cm=n=>n?n+' cm':'없음';
 $('baselineMax').innerText=cm(currentRow.every[k]);
 $('winner').innerText=names[model];
 $('winnerMax').innerText=cm(currentRow.full[k]);
 $('anyMax').innerText=cm(currentRow.any[k]);
 $('subtitle').innerText='턱 높이 (cm)';
 $('metrics').innerHTML='<thead><tr><th>스윙 궤적</th><th>앞발 높이</th><th>뒷발 높이</th><th>10 cm 유지</th><th>평지 속도</th><th>연속 5/5</th><th>한 번 이상 성공</th></tr></thead><tbody>'+limits.map(a=>'<tr class="'+(a.m===model?'selected':'')+'"><th>'+a.label+'</th><td>'+fixed(a.front,2)+' cm</td><td>'+fixed(a.rear,2)+' cm</td><td>'+fixed(a.ms,1)+' ms</td><td>'+fixed(a.vx,3)+' m/s</td><td><b>'+cm(a.every[k])+'</b></td><td>'+cm(a.any[k])+'</td></tr>').join('')+'</tbody>';""",
    )
    replace(
        "$('up').onclick",
        "$('total').onclick",
        """function winner(){
 const i=Number(strict);
 return limits.reduce((v,a)=>a.full[i]>v.full[i]?a:v)
}
$('baseline').onclick=()=>{model='sine';select()};
$('best').onclick=()=>{const v=winner();model=v.m;h=v.full[Number(strict)];distance=100;select()};""",
    )
    source = source.replace(
        '<section class="card pad"><h2>설정한', plot() + '<section class="card pad"><h2>설정한'
    )
    source = source.replace(
        "</script></html>",
        """for (const b of document.querySelectorAll('[data-demo]')) b.onclick=async()=>{
        h=10;model=b.dataset.demo;distance=100;await select();
        seek(69);$('scene').scrollIntoView({block:'center'})
    };</script></html>""",
    )
    return (
        source.replace("단일 턱 오르내리기", "스윙 궤적과 단일 턱 오르기")
        .replace("h=4,distance=92,model='classic'", "h=10,distance=100,model='box40'")
        .replace("model='classic';h=dr==='up'?4:10", "model='sine';h=4")
        .replace("<th>제어기</th>", "<th>스윙 궤적</th>")
        .replace("같은 제어기와 높이에서", "같은 설정과 턱 높이에서")
        .replace(
            "이전 정책의 결과는 기존 시뮬레이션을 재채점했습니다.",
            "기존 곡선은 이전 12 cm 설정의 80회를 재채점했습니다. 나머지 세 설정에서는 보행 중 스윙 궤적만 바꿨습니다.",
        )
        .replace(
            '<div id="speed" class="sub"></div>',
            '<div id="speed" class="sub"></div><div id="why" class="sub"></div>',
        )
        .replace(
            " $('tilt').innerText=",
            """ $('why').innerText='정지 사유　'+({distance:'55 cm 도달',timeout:'시간 만료',tilt:'기울기',side:'횡이탈'})[r.reason]+' · 최종 x '+sign(r.body)+' cm';
 $('tilt').innerText=""",
        )
        .replace(
            "통과로 셉니다.",
            "통과로 셉니다. 55 cm는 정지 명령을 내리는 지점입니다. 시간 만료로 정지한 경우에도 최종 판정 기준은 같습니다.",
        )
        .replace("Math.max(.17,p[2]-.12)", "Math.max(.17,p[2]-.081)")
        .replace("hpx/(.73+", "hpx/(.84+")
        .replace("모든 제어기에", "모든 설정에")
        .replace(
            "전진 명령은 같으며 가속 방식과 관절 제어는 각 제어기의 설정을 유지했습니다.",
            "최고 기록 버튼은 다섯 배치가 모두 성공한 가장 높은 턱을 선택합니다. 동률이면 표에서 위에 있는 설정을 선택합니다.",
        )
        .replace('matched.csv">동일 조건 비교', 'flat.csv">평지 측정')
        .replace(
            "</style>",
            "#metrics td{padding:4px 8px}#metrics tr.selected{background:#e1f1ef}#metrics{margin:10px 0}#metrics th{text-align:center}#metrics th:first-child{text-align:left;padding-left:6px}</style>",
        )
    )


def scene_code():
    # Use the very same 3D origin for the floor and the meshes at every replay frame.
    js = replay.scene_code()
    js = js.replace("x-=origin;return [cx", "x-=origin;y-=centerY;return [cx")
    js = js.replace("p[k+2]-.195", "p[k+2]-centerZ")
    assert "p[k+1]-centerY,p[k+2]-centerZ" in js and "y-=centerY" in js
    return js


def make(partial):
    records, summary, flat = build(partial)
    stats = []
    for m in PROFILES:
        replay.SOURCES[m] = FOLDERS[m]
        rows = [a for a in summary if a["model"] == m]
        fs = [a for a in flat if a["model"] == m]
        cols = ["passed", "strict"]
        stats.append(
            dict(
                m=m,
                label=LABELS[m],
                ms=mean(a["rear_above_10cm_ms"] for a in fs),
                full=[max((a["cm"] for a in rows if a[key] == 5), default=0) for key in cols],
                every=[v24.frontier(rows, m, "up", key) for key in cols],
                any=[max((a["cm"] for a in rows if a[key]), default=0) for key in cols],
                front=mean(a["front_cm"] for a in fs),
                rear=mean(a["rear_cm"] for a in fs),
                vx=mean(a["vx_mps"] for a in fs),
            )
        )
    payload = [dict(replay.pack(r), reason=r["reason"], body=r["body_x_cm"]) for r in records]
    html = (
        template()
        .replace("/*SCENE*/", scene_code())
        .replace("/*MESH*/", json.dumps(replay.old.surfaces()))
        .replace("/*VALUES*/", json.dumps(stats))
        .replace("/*DATA*/", json.dumps(payload, separators=(",", ":")))
    )
    name = "preview" if partial else "report"
    (ROOT / (name + ".html")).write_text(html, encoding="utf-8")
    print("Replays", len(payload), len(html))
    for s in stats:
        print(s["m"], s["every"], s["any"])


if __name__ == "__main__":
    make("--partial" in sys.argv)
