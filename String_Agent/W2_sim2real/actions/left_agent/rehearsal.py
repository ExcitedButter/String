"""Deterministic test plant for the supervisory policy. No device imports."""
from math import degrees
from supervisor import Window, Verify, REFERENCE_DEG, SPEED, ACC, TCP, LOAD, WORLD, GRAVITY
from math import radians


def synthetic(q, i):
    return dict(
        firmware="v2.7.1",
        robot_type=9,
        axes=6,
        mode=0,
        state=2,
        error_code=0,
        warn_code=0,
        cmd_num=0,
        motor_enable_mask=63,
        motor_brake_mask=63,
        collision_tool_type=1,
        collision_sensitivity=3,
        self_collision_detection=True,
        joints_rad=list(q),
        tcp_payload_kg=LOAD[0],
        tcp_center_of_mass_raw=LOAD[1:],
        tcp_offset_mm_rad=TCP,
        world_offset_mm_rad=WORLD,
        batch=i,
        received_ns=i * 200_000_000,
        gap_ms=200.0,
        diagnostics=dict(
            servo_status_codes=[[0, 0] for _ in q],
            mode_flags_agree=True,
            is_reduced_mode=True,
            config_mode_bits={"is_reduced_mode": True},
            target_joint_speed_rad_s=[0.0] * 6,
            gravity_direction=GRAVITY,
            report_bytes=574,
            cgpio_module_error_code=0,
            joint_min_speed=0.001,
            joint_max_speed=3.14,
            joint_min_acc=0.01,
            joint_max_acc=20.0,
        ),
    )


def trial(case="normal"):
    q = tuple(map(radians, REFERENCE_DEG))
    previous = None
    events = []
    for n in range(2):
        window = Window(previous)
        for i in range(1, 9):
            r = synthetic(q, i)
            if case == "mode":
                r["mode"] = 1
            if case == "return_refused" and n == 1:
                r["warn_code"] = 1
            if case == "batch" and i == 3:
                r["batch"] = 2
            window.see(r)
        step, blocks = window.decide()
        if not step:
            return dict(state="HOLD", issues=blocks, events=events)
        verify = Verify(step, r["received_ns"])
        events.append(
            dict(
                stage=step.name,
                delta_deg=round(degrees(step.goal[-1] - q[-1]), 6),
                result="SYNTHETIC_DISPATCH",
                trace=[],
            )
        )
        for k in range(1, 28):
            t = k * 0.2
            # Trapezoidal joint speed with symmetric acceleration and braking.
            ramp = SPEED / ACC
            duration = abs(step.goal[-1] - step.start[-1]) / SPEED + ramp
            remain = max(0, duration - t)
            direction = 1 if n == 0 else -1
            if t >= duration:
                angle = step.goal[-1]
            elif remain < ramp:
                angle = step.goal[-1] - direction * 0.5 * ACC * remain**2
            else:
                angle = step.start[-1] + direction * (
                    0.5 * ACC * t**2 if t < ramp else SPEED * (t - ramp / 2)
                )
            if case == "frozen":
                angle = step.start[-1]
            q = step.start[:5] + (angle,)
            r = synthetic(q, 8 + k)
            if t < duration and case != "frozen":
                r["state"] = 1
                r["diagnostics"]["target_joint_speed_rad_s"][-1] = direction * SPEED
            if case == "stale" and k == 2:
                r["gap_ms"] = 480.0
            if case == "other_axis" and k == 3:
                r["joints_rad"][1] += 0.01
            if case == "fault" and k == 3:
                r["error_code"] = 3
            state = verify.see(r)
            events[-1]["trace"].append([round(t, 2), round(degrees(q[-1]), 6), state])
            if state != "VERIFY":
                break
        events[-1]["result"] = verify.state
        if verify.state != "VERIFIED":
            return dict(state=verify.state, issues=[verify.issue], events=events)
        previous = step
    return dict(state="COMPLETE", issues=[], events=events)


def suite():
    wanted = {
        "normal": "COMPLETE",
        "mode": "HOLD",
        "batch": "HOLD",
        "fault": "UNKNOWN",
        "stale": "UNKNOWN",
        "frozen": "UNKNOWN",
        "other_axis": "UNKNOWN",
        "return_refused": "HOLD",
    }
    results = {k: trial(k) for k in wanted}
    for case, v in results.items():
        if v["state"] != wanted[case] or (case != "normal" and len(v["events"]) > 1):
            raise RuntimeError("Unexpected simulation outcome " + case)
    return results
