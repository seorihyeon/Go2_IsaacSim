"""Reuse the archived v24 trajectory renderer with the lift sweep controls."""

import json, sys
from statistics import mean
from lift_stats import build, ROOT, V24, LIFTS, FOLDERS, v24
import importlib.util
from trace import plot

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
        """<header><div><small>GO2　/　ISAAC SIM　·　25</small><h1>발 들기 높이에 따른 턱 오르기</h1>
<p class="sub">고전 보행 제어기　·　정면 0.50 m/s 명령　·　주기 0.40 s　·　PhysX 200 Hz</p></div>
<div class="group"><button id="baseline">기본 4.1 cm</button><button id="best">5/5 최고 기록</button></div></header>
<div class="top"><div><b>다섯 출발 거리에서 모두 성공한 연속 구간</b><div class="sub">1 cm부터 처음 실패한 높이 직전까지</div></div>
<div>기본 설정　<span class="num" id="baselineMax"></span></div><div><span id="winner"></span>　<span class="num" id="winnerMax"></span></div></div>""",
    )
    replace(
        "<footer>",
        "<b>판정 방법</b>",
        """<section class="card pad"><h2>설정한 높이와 실제 발 높이</h2>
<div class="overflow"><table id="metrics"></table></div>
<p class="sub">앞·뒷발 높이는 평지 주행 1.60~3.20초 구간의 보행 주기별 발 하단 최고점을 좌우 및 배치 거리별로 평균한 값입니다. 속도는 같은 구간의 몸통 전진 속도입니다. 각 행의 턱 기록은 위에서 선택한 판정 기준을 따릅니다.</p></section>
<footer>""",
    )
    replace(
        "const names=",
        "const distances=",
        """const names=Object.fromEntries(limits.map(a=>[a.m,'발 들기 '+a.lift+' cm']));""",
    )
    replace(
        " for(const [id,b]",
        " const heights=",
        """ for(const [id,b] of [['total',!strict],['tight',strict]])$(id).classList.toggle('on',b);
 const k=Number(strict),best=winner();
 $('baselineMax').innerText=limits[0].every[k]+' cm';
 $('winner').innerText=names[best.m];
 $('winnerMax').innerText=best.every[k]+' cm';
 $('subtitle').innerText='턱 높이 (cm)';
 $('metrics').innerHTML='<thead><tr><th>발 들기 설정</th><th>앞발 높이</th><th>뒷발 높이</th><th>평지 속도</th><th>연속 5/5</th><th>한 번 이상 성공</th></tr></thead><tbody>'+limits.map(a=>'<tr class="'+(a.m===model?'selected':'')+'"><th>'+a.lift+' cm</th><td>'+fixed(a.front,2)+' cm</td><td>'+fixed(a.rear,2)+' cm</td><td>'+fixed(a.vx,3)+' m/s</td><td><b>'+a.every[k]+' cm</b></td><td>'+a.any[k]+' cm</td></tr>').join('')+'</tbody>';""",
    )
    replace(
        "$('up').onclick",
        "$('total').onclick",
        """function winner(){
 const i=Number(strict);
 return limits.reduce((v,a)=>a.every[i]>v.every[i]?a:v)
}
$('baseline').onclick=()=>{model='L41';select()};
$('best').onclick=()=>{const v=winner();model=v.m;h=v.every[Number(strict)];distance=100;select()};""",
    )
    source = source.replace(
        '<section class="card pad"><h2>설정한', plot() + '<section class="card pad"><h2>설정한'
    )
    source = source.replace(
        "</script></html>",
        """for (const b of document.querySelectorAll('[data-demo]')) b.onclick=async()=>{
        h=8;model='L120';distance=Number(b.dataset.demo);await select();
        seek(69);$('scene').scrollIntoView({block:'center'})
    };</script></html>""",
    )
    return (
        source.replace("단일 턱 오르내리기", "발 들기 높이와 단일 턱 오르기")
        .replace("h=4,distance=92,model='classic'", "h=8,distance=92,model='L120'")
        .replace("model='classic';h=dr==='up'?4:10", "model='L41';h=4")
        .replace("<th>제어기</th>", "<th>발 들기 설정</th>")
        .replace("같은 제어기와 높이에서", "같은 설정과 턱 높이에서")
        .replace(
            "이전 정책의 결과는 기존 시뮬레이션을 재채점했습니다.",
            "기본 4.1 cm는 이전 오르기 80회를 재채점했습니다. 나머지 네 설정에서는 발 들기 목표만 바꿨습니다.",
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
        .replace("모든 제어기에", "모든 설정에")
        .replace(
            "전진 명령은 같으며 가속 방식과 관절 제어는 각 제어기의 설정을 유지했습니다.",
            "같은 높이가 여러 설정에서 전부 성공하면 가장 낮은 발 들기 설정을 대표로 표시합니다.",
        )
        .replace('matched.csv">동일 조건 비교', 'flat.csv">평지 측정')
        .replace(
            "</style>",
            "#metrics td{padding:4px 8px}#metrics tr.selected{background:#e1f1ef}#metrics{margin:10px 0}#metrics th{text-align:center}#metrics th:first-child{text-align:left;padding-left:6px}</style>",
        )
    )


def make(partial):
    records, summary, flat = build(partial)
    stats = []
    for mm in LIFTS:
        m = "L" + str(mm)
        replay.SOURCES[m] = FOLDERS[mm]
        rows = [a for a in summary if a["model"] == m]
        fs = [a for a in flat if a["lift_mm"] == mm]
        cols = ["passed", "strict"]
        stats.append(
            dict(
                m=m,
                lift=mm / 10,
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
        .replace("/*SCENE*/", replay.scene_code())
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
