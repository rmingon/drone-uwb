#!/usr/bin/env python3
"""
Reads a spin recording: which way each motor turns, which way its propeller
pushes.

  python3 tools/spin_fit.py tools/spin_last.json

The recording (bench.cpp, "spin") holds the gyro while each motor in turn runs
alone for a moment, the drone hung level by a string.

Turning: the frame turns against the propeller. The gyro's z points up, so a
frame that picks up a positive z rate turns anticlockwise seen from above, and
its propeller clockwise.

Pushing: a force F along z at (x, y) from the centre gives the torque
(y F, -x F). The corner a motor lifts or drops therefore says whether it pushes
up or down, given where the motor sits in the gyro's axes: MOTORS_MM, which
rests on the MPU-6050's axes as its datasheet draws them and on the board
layout. The same data fits a gyro mounted half a turn round with every thrust
reversed, so the check that settles up from down is another one: the scale.

Standard library only.
"""

import json
import math
import sys

STATE_PLUS = 1
MOTORS_MM = [(-34.4, 32.4), (-34.4, -32.6), (32.6, 34.4), (32.6, -34.6)]
PRE_FIT_S = 0.300
GAIN_AT_S = 0.200
GAIN_HALF_WINDOW_S = 0.020
ACCEL_FROM_S = 0.060
MIN_GAIN_DPS = 8.0
NOISE_FACTOR = 6.0
MIN_ALIGNMENT = 0.5


def line(times, values):
    n = len(times)
    mean_t = sum(times) / n
    mean_v = sum(values) / n
    spread = sum((t - mean_t) ** 2 for t in times)
    slope = sum((t - mean_t) * (v - mean_v) for t, v in zip(times, values)) / spread if spread else 0.0
    return mean_v - slope * mean_t, slope


def blocks(recording):
    dt = 1.0 / recording["rate_hz"]
    scale = recording["units_per_dps"]
    by_motor = {}
    for sample in recording["samples"]:
        by_motor.setdefault(sample[3] & 3, []).append(sample)
    found = {}
    for motor, samples in sorted(by_motor.items()):
        starts = [i for i, s in enumerate(samples) if (s[3] >> 2) & 3 == STATE_PLUS]
        if not starts:
            continue
        start = starts[0]
        found[motor] = {
            "times": [(i - start) * dt for i in range(len(samples))],
            "rates": [[s[axis] / scale for s in samples] for axis in range(3)],
            "on_s": len(starts) * dt,
        }
    return found


def measure(block):
    times = block["times"]
    result = []
    for rates in block["rates"]:
        before = [(t, v) for t, v in zip(times, rates) if -PRE_FIT_S <= t < 0]
        if len(before) < 10:
            raise ValueError("not enough rest before the motor starts")
        offset, slope = line([t for t, _ in before], [v for _, v in before])
        noise = math.sqrt(sum((v - offset - slope * t) ** 2 for t, v in before) / len(before))
        gained = [(t, v - offset - slope * t) for t, v in zip(times, rates) if 0 <= t < block["on_s"]]
        at = [g for t, g in gained if abs(t - GAIN_AT_S) <= GAIN_HALF_WINDOW_S]
        if not at:
            raise ValueError("the motor did not run long enough")
        later = [(t, g) for t, g in gained if t >= ACCEL_FROM_S]
        _, accel = line([t for t, _ in later], [g for _, g in later])
        gain = sum(at) / len(at)
        result.append({
            "gain": gain,
            "accel": accel,
            "noise": noise,
            "before": offset,
            "clear": abs(gain) > max(MIN_GAIN_DPS, NOISE_FACTOR * noise),
        })
    return result


def expected_tilt(motor, quarter_turns=0):
    x, y = MOTORS_MM[motor]
    tx, ty = y, -x
    for _ in range(quarter_turns % 4):
        tx, ty = -ty, tx
    norm = math.hypot(tx, ty)
    return tx / norm, ty / norm


def alignment(measured, motor, quarter_turns=0):
    gx, gy = measured[0]["gain"], measured[1]["gain"]
    norm = math.hypot(gx, gy)
    if norm == 0:
        return 0.0
    ex, ey = expected_tilt(motor, quarter_turns)
    return (gx * ex + gy * ey) / norm


def analyse(recording):
    result = {}
    for motor, block in blocks(recording).items():
        axes = measure(block)
        tilt = math.hypot(axes[0]["gain"], axes[1]["gain"])
        tilt_noise = math.hypot(axes[0]["noise"], axes[1]["noise"])
        cosine = alignment(axes, motor)
        result[motor] = {
            "axes": axes,
            "tilt": tilt,
            "tilt_clear": tilt > max(MIN_GAIN_DPS, NOISE_FACTOR * tilt_noise),
            "alignment": cosine,
            "alignment_quarter": alignment(axes, motor, 1),
        }
    return result


def report(recording, out=sys.stdout):
    def say(text=""):
        print(text, file=out, flush=True)

    result = analyse(recording)
    if not result:
        raise ValueError("no motor ran in this recording")
    say(f"spin: one motor at a time at duty {recording['delta']}/255, battery {recording['battery']:.2f} V, "
        f"{recording['late']} late wake-ups")
    say(f"rate gained {GAIN_AT_S * 1000:.0f} ms after the start, deg/s (noise before the start in brackets):")
    say("  motor      x (roll)        y (pitch)       z (yaw)       tilt against a push along +z")
    for motor, m in result.items():
        cells = "  ".join(f"{a['gain']:+7.1f} ({a['noise']:4.1f})" for a in m["axes"])
        say(f"  M{motor + 1}    {cells}    cos {m['alignment']:+.2f}")
    say()

    say("turning (seen from above):")
    turns = {}
    for motor, m in result.items():
        yaw = m["axes"][2]
        if not yaw["clear"]:
            say(f"  M{motor + 1}: unclear, the frame gained only {yaw['gain']:+.1f} deg/s in yaw")
            continue
        turns[motor] = 1 if yaw["gain"] > 0 else -1
        say(f"  M{motor + 1}: propeller {'clockwise' if yaw['gain'] > 0 else 'anticlockwise'} "
            f"(frame {yaw['gain']:+.1f} deg/s, {yaw['accel']:+.0f} deg/s2 once spun up)")
    if len(turns) == 4:
        good = turns[0] == turns[3] and turns[1] == turns[2] and turns[0] != turns[1]
        if good:
            say("  -> the diagonals M1-M4 and M2-M3 turn opposite ways: yaw balances")
        else:
            say("  -> NOT balanced: M1 and M4 must turn one way, M2 and M3 the other")
            for keep in (1, -1):
                wanted = {0: keep, 3: keep, 1: -keep, 2: -keep}
                wrong = [f"M{motor + 1}" for motor in range(4) if turns[motor] != wanted[motor]]
                say(f"     with M1 and M4 {'clockwise' if keep > 0 else 'anticlockwise'}: reverse {', '.join(wrong)}")
    say()

    say("pushing:")
    straight = sum(abs(m["alignment"]) for m in result.values())
    across = sum(abs(m["alignment_quarter"]) for m in result.values())
    if across > straight:
        say("  the tilts lie across the ones expected: the gyro's x and y are not where MOTORS_MM")
        say("  puts them, or the drone does not hang free. No verdict on the thrust.")
        return result
    pushes = {}
    for motor, m in result.items():
        if not m["tilt_clear"]:
            say(f"  M{motor + 1}: unclear, the frame gained only {m['tilt']:.1f} deg/s in tilt")
        elif abs(m["alignment"]) < MIN_ALIGNMENT:
            say(f"  M{motor + 1}: unclear, it tilts {m['tilt']:.1f} deg/s but not about its own corner "
                f"(cos {m['alignment']:+.2f})")
        else:
            pushes[motor] = 1 if m["alignment"] > 0 else -1
            say(f"  M{motor + 1}: pushes {'up' if m['alignment'] > 0 else 'DOWN'} "
                f"(tilt {m['tilt']:.1f} deg/s, cos {m['alignment']:+.2f})")
    if pushes and len(set(pushes.values())) == 1:
        say(f"  -> all {len(pushes)} read the same way")
    elif pushes:
        say("  -> they do not all push the same way")
    return result


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    with open(sys.argv[1]) as f:
        report(json.load(f))
