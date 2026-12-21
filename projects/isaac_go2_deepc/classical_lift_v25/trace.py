"""Two paired 200 Hz measurements, same foot and step at different placements."""

import numpy as np
from lift_stats import FOLDERS, judge


def plot():
    series = {}
    for d in [92, 100]:
        path = FOLDERS[120] / "raw" / f"up_08_50_{d:03}_+00.npz"
        b, f, stop, _ = judge.load(path)
        assert stop > 399 + 950
        t = (np.arange(len(b)) - 399) / 200
        x = f[:, 2, 0] * 100
        z = (f[:, 2, 2] - 0.022) * 100
        series[d] = (x, z)
        assert judge.score(path)["status"] == ("pass" if d == 92 else "blocked")
        if d == 100:
            first = np.flatnonzero((t >= 2.8) & (t <= 3.05))
            i = first[np.argmax(z[first])]
            initial = f"{z[i]:.1f}"
            offset = f"{-x[i]:.1f}"
            later = f"{max(z[(t >= 3.05) & (t < t[stop])]):.1f}"
    left, right = 68, 990
    tx = lambda u: left + (u - 2.75) * (right - left) / 2
    svg = [
        '<svg role="img" aria-label="왼쪽 뒷발 하단 높이와 턱으로부터의 수평 위치" viewBox="0 0 1040 358" style="width:100%;display:block;min-width:665px;font-size:13px;fill:#4a6570">'
    ]
    for j, (title, low, high, ticks) in enumerate(
        [
            ("발 하단 높이 (cm)", -1, 14, [0, 4, 8, 12]),
            ("발 중심의 수평 위치 (cm)", -20, 40, [-20, 0, 20, 40]),
        ]
    ):
        y0 = 33 + 165 * j
        ty = lambda v: y0 + 118 * (high - v) / (high - low)
        svg.append(f'<text x="10" y="{y0 - 11}" font-weight="bold">{title}</text>')
        for v in ticks:
            svg.append(
                f'<path d="M{left},{ty(v)} H{right}" stroke="#d6e1e4"/><text x="53" text-anchor="end" y="{ty(v) + 4}">{v}</text>'
            )
        for u in np.arange(2.75, 4.751, 0.25):
            svg.append(f'<path d="M{tx(u)},{y0} v118" stroke="#e7edef"/>')
            if j:
                svg.append(f'<text x="{tx(u)}" y="340" text-anchor="middle">{u:.2f}s</text>')
        for d, color in [(92, "#007871"), (100, "#c15a1c")]:
            y = series[d][1 - j]
            points = " ".join(f"{tx(k / 200):.2f},{ty(y[k + 399]):.2f}" for k in range(550, 951))
            svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2.4"/>')
        k = t[i]
        x0 = tx(k)
        val = series[100][1 - j][i]
        svg.append(
            f'<path d="M{x0},{y0} v118" stroke="#b6744b" stroke-dasharray="4 4"/><circle cx="{x0}" cy="{ty(val)}" r="4.5" fill="#c15a1c" stroke="#fff"/><text x="{x0 + 13}" y="{ty(val) + (11 if j else -6)}" style="font-weight:bold;fill:#9c441c">{val:.1f} cm</text>'
        )
        line = 0 if j else 8
        name = "모서리" if j else "8 cm 턱"
        svg.append(
            f'<path d="M{left},{ty(line)} H{right}" stroke="#637480" stroke-dasharray="5 5"/><text x="{right + 4}" y="{ty(line) + 4}" font-size="11">{name}</text>'
        )
    svg.append("</svg>")
    return f"""<section class="card pad" id="trace">
    <div class="bar"><h2>왼쪽 뒷발이 턱에 도달하는 순간</h2><div class="group">
    <button data-demo="92" style="color:#007871;font-weight:bold">━ 92 cm 배치 · 통과 ↗</button>
    <button data-demo="100" style="color:#b04c13;font-weight:bold">━ 100 cm 배치 · 미통과 ↗</button></div></div>
    <p class="sub">발 들기 12 cm · 턱 8 cm · 전진 시작 후 2.75~4.75초 · 200 Hz 측정 · 수평 위치가 음수이면 발 중심이 턱 앞에 있습니다.</p>
    <div class="overflow">{"".join(svg)}</div>
    <p>100 cm 배치에서 발이 {initial} cm 높이에 도달한 지점은 모서리 {offset} cm 앞이었습니다. 3.05초부터 정지 명령까지 최고 높이는 {later} cm였습니다.</p>
    </section>"""
