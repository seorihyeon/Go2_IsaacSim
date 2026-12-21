"""Derive the experiment runner from the unchanged, hashed v25 runner."""

from pathlib import Path
from hashlib import sha256

ROOT = Path(__file__).resolve().parent


def runner():
    base = ROOT.parent / "classical_lift_v25" / "run_lift.py"
    assert (
        sha256(base.read_bytes()).hexdigest()
        == "ac7f358bb9df1df65427047832abdc0402777eef91658bec8093056b9e4d6f3b"
    )
    s = base.read_text(encoding="utf-8-sig")
    setup = """    sys.path.insert(0, str(ROOT))
    import swing
    profile = os.environ["SWING_PROFILE"]
    assert profile in swing.PROFILES[1:]
    swing.install(profile)
    lift_mm = 120
    assert gait.LIFT == 0.120 and gait.Trot is Trot
    swing_sha = hashlib.sha256((ROOT / "swing.py").read_bytes()).hexdigest()
    out = ROOT / profile
"""
    s = s[: s.index("    lift_mm = int(")] + setup + s[s.index("    out.mkdir") :]
    return s.replace(
        "lift_mm=lift_mm, **samples", "lift_mm=lift_mm, profile=profile, swing_sha=swing_sha, **samples"
    )


if __name__ == "__main__":
    (ROOT / "run_swing.py").write_text(runner(), encoding="utf8")
