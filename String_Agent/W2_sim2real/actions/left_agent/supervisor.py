"""Pure left-arm policy. One fixed wrist excursion, no sockets, files or SDK calls."""
from dataclasses import dataclass
from math import degrees, isfinite, radians

# This is a neighbourhood check, never a command or a return-to-home pose.
# Synthetic regression fixture. No physical station registration is distributed.
REFERENCE_DEG = (10.0, -5.0, 50.0, 20.0, 35.0, 0.0)
WORLD = (0.0, 10.0, 0.0, 0.0, 0.0, 0.0)
GRAVITY = (0.0, 0.0, -1.0)
TCP = (0.0, 0.0, 83.6, 0.0, 0.0, 0.0)
LOAD = (0.277, 0.0, 0.0, 30.0)
STEP = radians(0.1)
SPEED = radians(0.1)
ACC = radians(1.0)
TOL = radians(0.01)
# 30002 supplies roughly five detailed observations/s on this controller.
RICH_MS = 350
FAST_MS = 100
SPAN_NS = 1_000_000_000
DEADLINE_NS = 5_000_000_000


def number(x):
    return type(x) in (int, float) and isfinite(x)


def vector(v, n):
    if not isinstance(v, (list, tuple)) or len(v) != n or not all(map(number, v)):
        raise ValueError("invalid_vector")
    return tuple(v)


def near(a, b, tol):
    return all(abs(i - j) <= tol for i, j in zip(vector(a, len(b)), b))


def reasons(r, *, moving=False):
    """An absent or malformed field cannot satisfy a precondition."""
    out = []

    def need(condition, name):
        if not condition:
            out.append(name)

    try:
        d = r["diagnostics"]
        for k in (
            "axes",
            "robot_type",
            "mode",
            "state",
            "error_code",
            "warn_code",
            "cmd_num",
            "motor_enable_mask",
            "motor_brake_mask",
            "collision_tool_type",
            "collision_sensitivity",
        ):
            if type(r[k]) is not int:
                raise ValueError(k)
        need(
            r["axes"] == 6
            and r["robot_type"] == 9
            and r["firmware"] == "v2.7.1"
            and d["report_bytes"] == 574,
            "controller",
        )
        need(r["mode"] == 0, "mode")
        need(r["state"] in ((1, 2) if moving else (2,)), "not_ready")
        need(r["error_code"] == r["warn_code"] == 0, "alarm")
        need(r["cmd_num"] in ((0, 1) if moving else (0,)), "queue")
        need(r["motor_enable_mask"] == r["motor_brake_mask"] == 63, "motor")
        need(
            r["self_collision_detection"] is True and 3 <= r["collision_sensitivity"] <= 5,
            "collision",
        )
        need(r["collision_tool_type"] == 1, "gripper_model")
        need(near((r["tcp_payload_kg"], *r["tcp_center_of_mass_raw"]), LOAD, 1e-5), "payload")
        need(near(r["tcp_offset_mm_rad"], TCP, 1e-4), "tcp")
        need(
            near(r["world_offset_mm_rad"], WORLD, 1e-4)
            and near(d["gravity_direction"], GRAVITY, 1e-5),
            "mount",
        )
        need(
            d["mode_flags_agree"] is True
            and d["is_reduced_mode"] is True
            and d["config_mode_bits"]["is_reduced_mode"] is True,
            "reduced",
        )
        need(
            len(d["servo_status_codes"]) == 6
            and all(vector(v, 2) == (0, 0) for v in d["servo_status_codes"])
            and d["cgpio_module_error_code"] == 0,
            "servo",
        )
        low, high, lo_acc, hi_acc = vector(
            [
                d[k]
                for k in ("joint_min_speed", "joint_max_speed", "joint_min_acc", "joint_max_acc")
            ],
            4,
        )
        need(0 < low <= SPEED <= high and 0 < lo_acc <= ACC <= hi_acc, "speed_range")
        velocity = vector(d["target_joint_speed_rad_s"], 6)
        need(
            max(map(abs, velocity[:5])) < 1e-7
            and abs(velocity[-1]) <= (SPEED * 1.1 if moving else 1e-7),
            "velocity",
        )
        q = vector(r["joints_rad"], 6)
        need(all(abs(degrees(x) - ref) <= 0.15 for x, ref in zip(q, REFERENCE_DEG)), "pose")
        need(number(r["gap_ms"]) and 0 <= r["gap_ms"] < RICH_MS, "rich_gap")
        need(
            type(r["received_ns"]) is int
            and r["received_ns"] > 0
            and type(r["batch"]) is int
            and r["batch"] > 0,
            "clock",
        )
    except (KeyError, TypeError, ValueError, OverflowError):
        out.append("invalid_report")
    return out


@dataclass(frozen=True)
class Leg:
    name: str
    start: tuple
    goal: tuple

    def validate(self):
        s = vector(self.start, 6)
        g = vector(self.goal, 6)
        sign = {"out": 1, "return": -1}[self.name]
        if s[:5] != g[:5] or not 0.85 * STEP <= sign * (g[-1] - s[-1]) <= STEP + 1e-9:
            raise ValueError("invalid_step")
        lower = radians(REFERENCE_DEG[5])
        if not all(abs(degrees(v) - a) <= 0.15 for v, a in zip(s, REFERENCE_DEG)) or abs(
            (s if sign == 1 else g)[5] - lower
        ) > radians(0.02):
            raise ValueError("outside_start_window")


class Window:
    """All observations in this window count. A failed check latches for this session."""

    def __init__(self, previous=None):
        self.previous = previous
        self.first = None
        self.last = None
        self.batches = 0
        self.blocks = set()

    def see(self, r):
        errors = reasons(r)
        self.blocks.update(errors)
        if "invalid_report" in errors or "clock" in errors:
            return
        if self.first is None:
            self.first = r
        if self.last is not None:
            dt = r["received_ns"] - self.last["received_ns"]
            if dt < 0 or dt >= RICH_MS * 1e6 or r["batch"] - self.last["batch"] != 1:
                self.blocks.add("batched_or_late")
            if dt == 0:
                self.blocks.add("batched_or_late")
        if not near(r["joints_rad"], self.first["joints_rad"], radians(0.002)):
            self.blocks.add("pose_changed")
        self.batches += int(self.last is None or r["batch"] != self.last["batch"])
        self.last = r
        if self.previous is None:
            if abs(degrees(r["joints_rad"][5]) - REFERENCE_DEG[5]) > 0.02:
                self.blocks.add("start_window")
        elif not near(r["joints_rad"], self.previous.goal, TOL):
            self.blocks.add("return_origin")

    def decide(self):
        issues = set(self.blocks)
        if self.batches < 6 or self.last["received_ns"] - self.first["received_ns"] < SPAN_NS:
            issues.add("short_window")
        if issues:
            return None, sorted(issues)
        q = tuple(self.last["joints_rad"])
        if self.previous is None:
            leg = Leg("out", q, q[:5] + (q[5] + STEP,))
        else:
            self.previous.validate()
            if self.previous.name != "out":
                return None, ["terminal"]
            # Never chase overshoot with a larger step or move any other joint.
            leg = Leg("return", q, q[:5] + (self.previous.start[5],))
        try:
            leg.validate()
        except ValueError:
            return None, ["step_envelope"]
        return leg, []


class Verify:
    """An ACK is not a completed motion. Require progress and independent settled frames."""

    def __init__(self, leg, sent_ns):
        leg.validate()
        if type(sent_ns) is not int or sent_ns <= 0:
            raise ValueError("invalid_clock")
        self.leg = leg
        self.batch = None
        self.sent = self.last = sent_ns
        self.progress = 0.0
        self.traversed = False
        self.settled = 0
        self.state = "VERIFY"
        self.issue = None

    def see(self, r):
        if self.state != "VERIFY":
            return self.state
        err = reasons(r, moving=True)
        if err:
            return self.stop(err[0])
        t = r["received_ns"]
        if self.batch is not None and r["batch"] != self.batch + 1:
            return self.stop("batch")
        self.batch = r["batch"]
        if t <= self.last or t - self.last >= RICH_MS * 1e6 or t - self.sent > DEADLINE_NS:
            return self.stop("deadline_or_gap")
        dt = (t - self.last) / 1e9
        self.last = t
        q = tuple(r["joints_rad"])
        start, goal = self.leg.start, self.leg.goal
        if not near(q[:5], start[:5], TOL):
            return self.stop("other_axis")
        sign = 1 if goal[-1] > start[-1] else -1
        delta = (q[-1] - start[-1]) * sign
        if delta < self.progress - TOL or delta > abs(goal[-1] - start[-1]) + TOL:
            return self.stop("unexpected_progress")
        if (
            delta > SPEED * 1.1 * (t - self.sent) / 1e9 + TOL
            or delta - self.progress > SPEED * 1.1 * dt + TOL
        ):
            return self.stop("unexpected_speed")
        if r["state"] == 1 and TOL < delta < abs(goal[-1] - start[-1]) - TOL:
            self.traversed = True
        if delta >= abs(goal[-1] - start[-1]) - TOL and not self.traversed:
            return self.stop("unobserved_move")
        self.progress = max(delta, self.progress)
        at_goal = (
            near(q, goal, TOL)
            and r["state"] == 2
            and not r["cmd_num"]
            and abs(r["diagnostics"]["target_joint_speed_rad_s"][-1]) < 1e-7
        )
        self.settled = self.settled + 1 if at_goal else 0
        if self.settled >= 3:
            self.state = "VERIFIED"
        return self.state

    def stop(self, reason):
        if self.state == "VERIFY":
            self.state = "UNKNOWN"
            self.issue = reason
        return self.state
