"""Second floating G1 on the shared humanoid runner. No animation keys or ball observations."""

from pathlib import Path
from hashlib import sha256

from play import BASE, HERE, MODEL_SHA256, RIG, digest, execute, read_json, require, atomic_json
from defense_motion import generate

Q0 = "0a2aae399ab988cbd1f09978544413895094aff0adac9cc65bd29860453ac5f2"
TARGETS = "fe6f0b01552ff44734283f5c8bdb9f45fe868fdadf0ef911331d27c7965b8afa"
ID = "O01.olympics.duel.guard"


def guarding(model, out):
    raw = Path(model).read_bytes()
    require(sha256(raw).hexdigest() == MODEL_SHA256, "Expected O01-B")
    xml, q, u = generate(raw.decode())
    require(digest(q) == Q0 and digest(u) == TARGETS, "Unexpected defensive plan")
    names = sum(read_json(RIG)["groups"].values(), [])
    sources = [
        Path(model),
        Path(__file__),
        HERE / "defense_motion.py",
        HERE / "olympic_motion.py",
        HERE / "play.py",
        *(BASE / name for name in ["kinematics.py", "gait.py"]),
    ]
    return execute(
        out, ID, xml, names, u, sources, "G1-W02 support preview with lateral recovery and joint PD"
    )


def defend(model, folder, offense):
    from guard_checks import evaluate_duel

    opponent = guarding(model, folder / "guard")
    report = evaluate_duel(offense, opponent, folder / "paired")
    atomic_json(folder / "match.json", report)
    require(
        report["passed"], "Failed court checks " + str([k for k, v in report["checks"].items() if not v])
    )
    return report["checks"]
