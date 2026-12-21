"""Generate the v24 ascent runner with isolated outputs and one varied parameter."""

import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent
original = ROOT.parent / "classical_step_v24" / "run_steps.py"


def generate():
    assert (
        hashlib.sha256(original.read_bytes()).hexdigest()
        == "b8536d2abb28427ae4e19f4b90fe94f3b2180f05fa659879e0151d4b739f5837"
    )
    source = original.read_text(encoding="utf-8-sig")
    changes = [
        ('group = os.environ.get("STEP_SET", "all")', 'group = "up"'),
        (
            '    dest = ROOT / "raw"',
            '''    import gait
    lift_mm = int(os.environ["LIFT_MM"])
    assert lift_mm in (60, 80, 100, 120)
    assert gait.LIFT == 0.041 and gait.Trot is Trot
    gait.LIFT = lift_mm / 1000.0
    out = ROOT / f"lift_{lift_mm:03}"
    out.mkdir(exist_ok=True)
    print("LIFT_MM", lift_mm, flush=True)
    dest = out / "raw"''',
        ),
        ('(ROOT / (group + "_scene.json"))', '(out / (group + "_scene.json"))'),
        ("sha=sha, **samples", "sha=sha, lift_mm=lift_mm, **samples"),
    ]
    for before, after in changes:
        assert source.count(before) == 1
        source = source.replace(before, after)
    return source


if __name__ == "__main__":
    (ROOT / "run_lift.py").write_text(generate(), encoding="utf-8")
