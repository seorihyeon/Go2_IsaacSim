"""Nominal swing at constant 0.5 m/s, before posture and speed feedback."""

import numpy as np
from swing_stats import PROFILES, LABELS
import swing


def plot():
    panels = []
    for name in PROFILES:
        swing.install(name)
        gait = swing.gait
        dots = []
        for s in np.linspace(0, 1, 201):
            time = 1.2 + 0.4 * (0.62 + 0.38 * s)
            p = gait.trajectory(time, 0.5, 10.0, 0.0)[0][0]
            x = 100 * (p[0] + 0.062 + 0.5 * 0.152 * s)
            z = 100 * (p[2] + 0.298)
            dots.append((x, z))
        pts = np.asarray(dots)
        assert abs(pts[:, 1].max() - 12) < 1e-6 and abs(pts[-1, 0] - 20) < 1e-6

        def xy(pair):
            x, z = pair
            return 30 + x * 9.9, 144 - z * 9.9

        coords = " ".join(f"{x:.2f},{y:.2f}" for x, y in map(xy, dots))
        color = dict(sine="#647896", hold20="#1a6aab", hold40="#a86016", box40="#007361")[name]
        marks = "".join(
            f'<circle cx="{x:.2f}" cy="{y:.2f}" r="3.2" fill="white" stroke="{color}" stroke-width="1.6"/>'
            for x, y in map(xy, dots[::20])
        )
        info = dict(
            sine="정점 1회", hold20="30.4 ms 유지", hold40="60.8 ms 유지", box40="유지 중에만 전진"
        )[name]
        panels.append(f"""<button class="profile" data-demo="{name}"><b style="color:{color}">{LABELS[name]}</b>
        <svg viewBox="0 0 254 172" style="display:block;width:100%;fill:#536673;font-size:12px" aria-label="{LABELS[name]} 발 목표 궤적">
        <path d="M30 25H228V144H30Z M30 85H228 M129 25V144" stroke="#d1dfe3" fill="none" stroke-dasharray="4 4"/>
        <path d="M30 25V144H228" fill="none" stroke="#a0b5c1"/><text x="6" y="29">12</text><text x="13" y="89">6</text>
        <text x="26" y="161">0</text><text x="121" y="161">10</text><text x="220" y="161">20</text>
        <polyline points="{coords}" stroke="{color}" stroke-width="2.8" fill="none"/>{marks}
        </svg><span class="sub">{info}</span></button>""")
    return (
        """<section class="card pad" id="trace"><h2>스윙 152 ms 동안의 발 목표 궤적</h2>
    <p class="sub">가로는 전진 거리, 세로는 발 높이입니다. 단위는 cm이며 점 간격은 15.2 ms입니다. 각 궤적을 누르면 100 cm 배치에서 10 cm 턱에 도전한 기록을 재생할 수 있습니다.</p>
    <div class="profiles">"""
        + "".join(panels)
        + """</div>
    <p class="sub">몸통이 일정하게 0.50 m/s로 전진한다고 가정한 보정 전 목표입니다. 실제 발 위치는 위의 리플레이에서 확인할 수 있습니다.</p></section>
    <style>.profiles{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:15px;margin:14px 0}.profile{padding:12px 6px 10px}.profile b{font-size:15px}.profile svg{margin:0 auto;max-width:280px}@media(max-width:800px){.profiles{grid-template-columns:repeat(2,minmax(0,1fr))}}</style>"""
    )
