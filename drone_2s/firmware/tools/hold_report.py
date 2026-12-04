#!/usr/bin/env python3

import json
import os
import sys

RAMPING = 0x80
YAW_STEP = 0x10
STATE_MASK = 0x0C
STATE_PLUS = 0x04
KICK_WINDOW_S = 0.9
SETTLED_FROM_S = 0.5
SECOND_S = 1.0
GROWING_FACTOR = 1.5
AXES = ("roll", "pitch", "yaw")


def rms(values):
    return (sum(v * v for v in values) / len(values)) ** 0.5 if values else 0.0


def analyse(recording):
    if recording.get("kind") != "hold":
        raise ValueError("not a recording of the hold test")
    samples = recording["samples"]
    dt = 1.0 / recording["rate_hz"]
    scale = recording["units_per_dps"]
    bias = recording["bias"]
    rates = [[sample[axis] / scale - bias[axis] for sample in samples] for axis in range(3)]
    start = next((i for i, sample in enumerate(samples) if not sample[3] & RAMPING), None)
    if start is None or len(samples) - start < int(2 * SECOND_S / dt):
        raise ValueError("the run is too short")
    angles = [[0.0] * len(samples) for _ in range(3)]
    for axis in range(3):
        total = 0.0
        for i in range(start, len(samples)):
            total += rates[axis][i] * dt
            angles[axis][i] = total

    per_second = []
    step = int(SECOND_S / dt)
    for begin in range(start, len(samples) - step + 1, step):
        per_second.append([rms(rates[axis][begin:begin + step]) for axis in range(3)])
    stepping = [i for i, sample in enumerate(samples) if sample[3] & YAW_STEP]
    kicked = per_second[:(stepping[0] - start) // step] if stepping else per_second

    kicks = []
    for motor in range(4):
        first = next((i for i, sample in enumerate(samples)
                      if sample[3] & STATE_MASK == STATE_PLUS and sample[3] & 0x03 == motor
                      and not sample[3] & (RAMPING | YAW_STEP)), None)
        if first is None:
            continue
        end = min(len(samples), first + int(KICK_WINDOW_S / dt))
        settled = first + int(SETTLED_FROM_S / dt)
        kicks.append({
            "motor": motor + 1,
            "peak_dps": [max(abs(v) for v in rates[axis][first:end]) for axis in range(3)],
            "left_dps": [rms(rates[axis][settled:end]) for axis in range(3)],
            "moved_deg": [max(angles[axis][first:end]) - min(angles[axis][first:end]) for axis in range(3)],
        })

    yaw = None
    target = recording.get("yaw_step", 0)
    if stepping and target:
        first, last = stepping[0], stepping[-1]
        origin = angles[2][first - 1]
        travel = [(angles[2][i] - origin) / target for i in range(first, last + 1)]
        reached = next((i for i, value in enumerate(travel) if value >= 0.63), None)
        back = [(angles[2][i] - origin) / target for i in range(last + 1, len(samples))]
        yaw = {
            "target_deg": target,
            "rise_s": None if reached is None else reached * dt,
            "overshoot": max(0.0, max(travel) - 1.0),
            "end_of_step": travel[-1],
            "end_of_return": back[-1] if back else None,
        }

    duties = [[sample[4 + motor] for sample in samples[start:]] for motor in range(4)]
    return {
        "seconds": per_second,
        "kicks": kicks,
        "yaw": yaw,
        "tilt_deg": [max(abs(v) for v in angles[axis][start:]) for axis in range(3)],
        "end_deg": [angles[axis][-1] for axis in range(3)],
        "mean_duty": [sum(values) / len(values) for values in duties],
        "growing": [axis for axis in range(3)
                    if len(kicked) >= 3 and kicked[-1][axis] > GROWING_FACTOR * kicked[1][axis]
                    and kicked[-1][axis] > 20.0],
    }


def report(recording, out=sys.stdout):
    result = analyse(recording)
    print(f"hold: base {recording['base']}, kicks of {recording['delta']}, battery {recording['battery']:.2f} V, "
          f"{recording['late']} late wake-ups", file=out)
    print("how much it moved, rms deg/s, second by second:", file=out)
    for index, second in enumerate(result["seconds"]):
        print(f"  {index} to {index + 1} s   roll {second[0]:6.1f}   pitch {second[1]:6.1f}   yaw {second[2]:6.1f}",
              file=out)
    print("angle held, degrees from where the motors started:", file=out)
    for axis, name in enumerate(AXES):
        print(f"  {name:5}  furthest {result['tilt_deg'][axis]:5.1f}   at the end {result['end_deg'][axis]:+6.1f}",
              file=out)
    print("each motor's kick: peak rate, angle swept, and rate left after "
          f"{SETTLED_FROM_S:.1f} s (roll pitch yaw):", file=out)
    for kick in result["kicks"]:
        peak = "  ".join(f"{v:5.0f}" for v in kick["peak_dps"])
        moved = "  ".join(f"{v:4.1f}" for v in kick["moved_deg"])
        left = "  ".join(f"{v:4.1f}" for v in kick["left_dps"])
        print(f"  M{kick['motor']}  peak {peak} deg/s   swept {moved} deg   left {left} deg/s rms", file=out)
    yaw = result["yaw"]
    if yaw:
        rise = "never reached 63 %" if yaw["rise_s"] is None else f"63 % after {yaw['rise_s'] * 1000:.0f} ms"
        back = "" if yaw["end_of_return"] is None else f", {yaw['end_of_return'] * 100:.0f} % left after the return"
        print(f"yaw step of {yaw['target_deg']:+.0f} deg: {rise}, overshoot {yaw['overshoot'] * 100:.0f} %, "
              f"at {yaw['end_of_step'] * 100:.0f} % when it ended{back}", file=out)
    print("mean duty per motor: " + "  ".join(f"M{m + 1} {v:.1f}" for m, v in enumerate(result["mean_duty"])),
          file=out)
    if result["growing"]:
        print("-> the motion GROWS on " + ", ".join(AXES[axis] for axis in result["growing"])
              + ": the loop is not stable there", file=out)
    else:
        print("-> no axis grows: the loop is stable on the string", file=out)
    return result


def report_hop(recording, out=sys.stdout):
    if recording.get("kind") != "hop":
        raise ValueError("not a recording of the hop test")
    samples = recording["samples"]
    if not samples:
        raise ValueError("nothing recorded")
    dt = 1.0 / recording["rate_hz"]
    scale = recording["units_per_dps"]
    bias = recording["bias"]
    planned_s = (recording["pre_ms"] + recording["pulse_ms"] + recording["rest_ms"]) / 1000.0
    lasted_s = len(samples) * dt
    cut = lasted_s < planned_s - 0.05
    rates = [[sample[axis] / scale - bias[axis] for sample in samples] for axis in range(3)]
    angles = [[0.0] * len(samples) for _ in range(3)]
    for axis in range(3):
        total = 0.0
        for i in range(len(samples)):
            total += rates[axis][i] * dt
            angles[axis][i] = total

    print(f"hop: up to {recording['base']}/255 ({recording['battery'] * recording['base'] / 255:.2f} V average), "
          f"battery {recording['battery']:.2f} V, {recording['late']} late wake-ups, "
          + (f"CUT after {lasted_s:.2f} s of {planned_s:.2f}" if cut else f"ran its {planned_s:.2f} s"), file=out)
    print("the loop " + (f"holds the attitude from {recording['delta']}/255 on" if recording.get("delta")
                         else "only damps, the whole run"), file=out)
    print("   time   motors   roll  pitch    yaw (deg)   moving (deg/s rms)   each motor against the four's mean",
          file=out)
    step = int(HOP_STEP_S / dt)
    for begin in range(0, len(samples), step):
        chunk = range(begin, min(len(samples), begin + step))
        duties = [sum(samples[i][4 + motor] for i in chunk) / len(chunk) for motor in range(4)]
        mean = sum(duties) / 4
        moving = max(rms([rates[axis][i] for i in chunk]) for axis in range(3))
        last = chunk[-1]
        offsets = " ".join(f"{duty - mean:+5.1f}" for duty in duties)
        holding = "  holding" if samples[last][3] & YAW_STEP else ""
        print(f"  {begin * dt:5.2f}   {mean:6.1f}  {angles[0][last]:+5.1f}  {angles[1][last]:+5.1f}  "
              f"{angles[2][last]:+5.1f}        {moving:6.1f}             {offsets}{holding}", file=out)
    furthest = [max(abs(v) for v in angles[axis]) for axis in range(3)]
    print(f"furthest: roll {furthest[0]:.1f} deg, pitch {furthest[1]:.1f} deg, yaw {furthest[2]:.1f} deg; "
          f"fastest turn {max(max(abs(v) for v in rates[axis]) for axis in range(3)):.0f} deg/s", file=out)
    return {"cut": cut, "furthest_deg": furthest, "lasted_s": lasted_s}


HOP_STEP_S = 0.25


if __name__ == "__main__":
    default = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hold_last.json")
    with open(sys.argv[1] if len(sys.argv) > 1 else default) as f:
        loaded = json.load(f)
    (report_hop if loaded.get("kind") == "hop" else report)(loaded)
