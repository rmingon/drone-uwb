#!/usr/bin/env python3

import json
import math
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
FREE = 0x10
SETTLE = 0x20
ATT_STEP_S = 0.5
STILL_DPS = 3.0
STILL_G = 0.05
STILL_S = 0.3
SMOOTH_BLOCKS = 10
TRIED_GAINS = (0.0, 0.1, 0.3, 0.5, 1.0, 2.0)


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


def up_from(roll_deg, pitch_deg):
    up = [-math.tan(math.radians(pitch_deg)), math.tan(math.radians(roll_deg)), 1.0]
    norm = math.sqrt(sum(v * v for v in up))
    return [v / norm for v in up]


def up_angles(up):
    return math.degrees(math.atan2(up[1], up[2])), -math.degrees(math.atan2(up[0], up[2]))


def up_turn(up, rate_dps, dt):
    w = [math.radians(v) * dt for v in rate_dps]
    turned = [up[0] + up[1] * w[2] - up[2] * w[1], up[1] + up[2] * w[0] - up[0] * w[2],
              up[2] + up[0] * w[1] - up[1] * w[0]]
    norm = math.sqrt(sum(v * v for v in turned))
    return [v / norm for v in turned]


def attitude(recording, flight_gain=None):
    rows = recording.get("attitude_samples") or []
    if not rows:
        return []
    samples = recording["samples"]
    every = recording["attitude_every"]
    dt = 1.0 / recording["rate_hz"]
    scale = recording["units_per_dps"]
    bias = recording["bias"]
    hop = recording.get("kind") == "hop"
    if flight_gain is None:
        flight_gain = recording["flight_gain"]
    up = up_from(*recording["stand"])
    dead = list(up)
    weight = recording.get("weight_g", 1.0)
    recent = []
    out = []
    for block, row in enumerate(rows):
        indexes = range(block * every, min(len(samples), (block + 1) * every))
        if not indexes:
            break
        moving = 0.0
        for i in indexes:
            rate = [samples[i][axis] / scale - bias[axis] for axis in range(3)]
            moving = max(moving, max(abs(v) for v in rate))
            up = up_turn(up, rate, dt)
            dead = up_turn(dead, rate, dt)
        phase = samples[indexes[-1]][3]
        if not hop:
            gain = flight_gain
        elif phase & SETTLE:
            gain = 0.0
        elif phase & FREE:
            gain = flight_gain
        else:
            gain = recording["ground_gain"]
        accel = [value / recording["units_per_g"] for value in row[:3]]
        norm = math.sqrt(sum(v * v for v in accel)) / weight
        recent = (recent + [accel])[-SMOOTH_BLOCKS:]
        smooth = [sum(a[axis] for a in recent) / len(recent) for axis in range(3)]
        if norm > 0 and abs(norm - 1.0) <= recording["accel_band_g"]:
            blend = gain * every * dt
            pulled = [u + blend * (a / norm - u) for u, a in zip(up, accel)]
            length = math.sqrt(sum(v * v for v in pulled))
            up = [v / length for v in pulled]
        out.append({
            "t": (block + 1) * every * dt,
            "duty": sum(sum(samples[i][4:8]) for i in indexes) / (4.0 * len(indexes)),
            "phase": phase,
            "moving": moving,
            "norm": norm,
            "accel": up_angles(smooth) if norm > 0 else None,
            "fused": up_angles(up),
            "dead": up_angles(dead),
            "firmware": (row[3] / recording["units_per_deg"], row[4] / recording["units_per_deg"]),
            "height": row[5] / recording["units_per_m"] if len(row) > 5 and recording.get("baro") else None,
            "lift": sum(a * u for a, u in zip(accel, up)) / weight - 1.0,
            "position": (row[6] / 1000.0, row[7] / 1000.0) if len(row) > 8 and row[8] >= 0 else None,
            "position_age_s": row[8] / 1000.0 if len(row) > 8 and row[8] >= 0 else None,
            "estimate": (row[9] / 1000.0, row[10] / 1000.0) if len(row) > 14 else None,
            "speed": (row[11] / 1000.0, row[12] / 1000.0) if len(row) > 14 else None,
            "lean": (row[13] / recording["units_per_deg"], row[14] / recording["units_per_deg"])
            if len(row) > 14 else None,
            "climb": (row[15] / 1000.0, row[16] / 1000.0, row[17] / 1000.0,
                      row[18] / recording.get("units_per_duty", 100.0)) if len(row) > 18 else None,
            "supply": row[19] / 1000.0 if len(row) > 19 and row[19] > 0 else None,
        })
    return out


def report_height(rows, step_s, out):
    if not rows or rows[0]["height"] is None:
        return {}
    block_s = rows[0]["t"]
    step = max(1, round(step_s / block_s))
    changes = sum(1 for before, after in zip(rows, rows[1:]) if after["height"] != before["height"])
    print(f"height from the barometer, {changes / (len(rows) * block_s):.0f} new readings a second:", file=out)
    print("   time   height (cm)   spread (cm)   pushed up (g)   motors", file=out)
    table = []
    for begin in range(0, len(rows) - step + 1, step):
        chunk = rows[begin:begin + step]
        heights = [row["height"] * 100.0 for row in chunk]
        mean = sum(heights) / len(heights)
        spread = (sum((h - mean) ** 2 for h in heights) / len(heights)) ** 0.5
        lift = sum(row["lift"] for row in chunk) / len(chunk)
        duty = sum(row["duty"] for row in chunk) / len(chunk)
        table.append({"t": chunk[-1]["t"], "height_cm": mean, "spread_cm": spread, "lift_g": lift, "duty": duty})
        print(f"  {chunk[-1]['t']:5.2f}      {mean:+7.1f}        {spread:5.1f}          {lift:+5.2f}    {duty:5.1f}",
              file=out)
    return {"table": table, "readings_per_s": changes / (len(rows) * block_s)}


def report_position(rows, step_s, out, recording=None):
    known = [row for row in rows if row["position"] is not None]
    if not known:
        return {}
    block_s = rows[0]["t"]
    origin = known[0]["position"]
    changes = sum(1 for before, after in zip(known, known[1:]) if after["position"] != before["position"])
    print(f"position from the anchors, {changes / (len(known) * block_s):.0f} new ones a second, in cm from "
          "where it started, x toward motors 3-4 and y toward motors 1-3 as the drone stood when the heading "
          "was surveyed:", file=out)
    print("   time       x       y   spread   oldest (ms)", file=out)
    step = max(1, round(step_s / block_s))
    table = []
    for begin in range(0, len(rows) - step + 1, step):
        chunk = [row for row in rows[begin:begin + step] if row["position"] is not None]
        if not chunk:
            continue
        xs = [(row["position"][0] - origin[0]) * 100.0 for row in chunk]
        ys = [(row["position"][1] - origin[1]) * 100.0 for row in chunk]
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        spread = (sum((x - mx) ** 2 + (y - my) ** 2 for x, y in zip(xs, ys)) / len(xs)) ** 0.5
        oldest = max(row["position_age_s"] for row in chunk) * 1000.0
        table.append({"t": chunk[-1]["t"], "x_cm": mx, "y_cm": my, "spread_cm": spread, "oldest_ms": oldest})
        print(f"  {chunk[-1]['t']:5.2f}  {mx:+6.1f}  {my:+6.1f}    {spread:5.1f}        {oldest:5.0f}", file=out)
    result = {"table": table, "new_per_s": changes / (len(known) * block_s)}
    followed = [row for row in rows if row["estimate"] is not None and row["phase"] & FREE
                and not row["phase"] & SETTLE]
    if followed:
        capture_s = (recording or {}).get("position_capture_ms", 0) / 1000.0
        home = followed[min(len(followed) - 1, round(capture_s / block_s))]["estimate"]
        moved = (recording or {}).get("position_moved") or [0.0, 0.0]
        home = (home[0] + moved[0], home[1] + moved[1])
        if moved[0] or moved[1]:
            print(f"once in the air the anchors saw the drone {moved[0] * 100:+.0f} cm toward motors 3-4 and "
                  f"{moved[1] * 100:+.0f} cm toward motors 1-3 of where they saw it on the floor: the place on the "
                  "floor was wrong, the place held is counted from the corrected one", file=out)
        where = f"where it was {capture_s:.1f} s after leaving the floor" if capture_s > 0 else "where it left the floor"
        print(f"the drone's own figure in flight, from the anchors and its tilt, in cm from the place it held ({where}), "
              f"and the lean it asked for to come back:", file=out)
        print("   time   anchors x     y   figure x     y   speed x     y (cm/s)   lean roll  pitch (deg)", file=out)
        for row in followed[step - 1::step]:
            seen = row["position"] or home
            print(f"  {row['t']:5.2f}     {(seen[0] - home[0]) * 100:+6.1f} {(seen[1] - home[1]) * 100:+6.1f}    "
                  f"{(row['estimate'][0] - home[0]) * 100:+6.1f} {(row['estimate'][1] - home[1]) * 100:+6.1f}   "
                  f"{row['speed'][0] * 100:+6.1f} {row['speed'][1] * 100:+6.1f}              "
                  f"{row['lean'][0]:+5.2f}  {row['lean'][1]:+5.2f}", file=out)
        away = [math.hypot(row["estimate"][0] - home[0], row["estimate"][1] - home[1]) * 100.0 for row in followed]
        result["away_cm"] = max(away)
        result["end_cm"] = ((followed[-1]["estimate"][0] - home[0]) * 100.0,
                            (followed[-1]["estimate"][1] - home[1]) * 100.0)
        print(f"furthest from the place it held: {max(away):.0f} cm; at the end {result['end_cm'][0]:+.0f} cm toward "
              f"motors 3-4 and {result['end_cm'][1]:+.0f} cm toward motors 1-3", file=out)
    return result


def report_climb(rows, step_s, out, recording):
    target = recording.get("height_cm", 0)
    followed = [row for row in rows if row["climb"] is not None and row["phase"] & FREE and not row["phase"] & SETTLE]
    if not target or not followed:
        return {}
    block_s = rows[0]["t"]
    step = max(1, round(step_s / block_s))
    ramp = recording.get("height_ramp", 0)
    aim = f"duty rising {ramp:.1f}/255 a second, brought down at {target:.0f} cm," if ramp else f"to climb to {target:.0f} cm"
    print(f"height, {aim} with {recording.get('height_duty', 0):.0f}/255 more at most: what the "
          f"anchors see, the drone's own figure, and the duty it adds", file=out)
    print("   time   anchors (cm)   figure (cm)   speed (cm/s)   duty added   motors   battery (V)", file=out)
    for row in followed[step - 1::step]:
        seen, figure, speed, added = row["climb"]
        supply = "    -" if row["supply"] is None else f"{row['supply']:5.2f}"
        print(f"  {row['t']:5.2f}       {seen * 100:+6.1f}        {figure * 100:+6.1f}         {speed * 100:+6.1f}       "
              f"{added:+6.2f}    {row['duty']:5.1f}         {supply}", file=out)
    highest = max(row["climb"][1] for row in followed)
    most = max(row["climb"][3] for row in followed)
    print(f"highest by its own figure: {highest * 100:.0f} cm; most duty added: {most:+.1f}", file=out)
    return {"highest_cm": highest * 100.0, "most_duty": most}


def pair(values):
    return "    -     -" if values is None else f"{values[0]:+5.1f} {values[1]:+5.1f}"


def off(a, b):
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]))


def report_att(recording, out=sys.stdout):
    if recording.get("kind") != "att":
        raise ValueError("not a recording of the att test")
    rows = attitude(recording)
    if not rows:
        raise ValueError("nothing recorded")
    block_s = rows[0]["t"]
    print(f"the accelerometer reads {recording.get('weight_g', 1.0):.2f} g at rest; the weight column is against "
          "that", file=out)
    print(f"att: {rows[-1]['t']:.1f} s by hand, the accelerometer pulling at {recording['flight_gain']:.2f} /s, "
          f"started at roll {recording['stand'][0]:+.1f} pitch {recording['stand'][1]:+.1f} deg, "
          f"{recording['late']} late wake-ups", file=out)
    print("angles from level, degrees (roll pitch):", file=out)
    print("   time   accelerometer   gyro with it    gyro alone     weight   turning (deg/s)", file=out)
    step = max(1, round(ATT_STEP_S / block_s))
    for row in rows[step - 1::step]:
        print(f"  {row['t']:5.2f}    {pair(row['accel'])}    {pair(row['firmware'])}   {pair(row['dead'])}"
              f"       {row['norm']:5.2f}          {row['moving']:6.1f}", file=out)
    replay = max(off(row["fused"], row["firmware"]) for row in rows)
    print(f"the drone's own figure and its replay here agree within {replay:.2f} deg", file=out)
    need = max(1, round(STILL_S / block_s))
    still = [row for index, row in enumerate(rows)
             if index + 1 >= need and row["accel"] is not None
             and all(r["moving"] < STILL_DPS and abs(r["norm"] - 1.0) < STILL_G for r in rows[index + 1 - need:index + 1])]
    result = {"replay_deg": replay, "still": len(still), "height": report_height(rows, ATT_STEP_S, out),
              "position": report_position(rows, ATT_STEP_S, out, recording)}
    if still:
        result["fused_deg"] = max(off(row["firmware"], row["accel"]) for row in still)
        result["dead_deg"] = max(off(row["dead"], row["accel"]) for row in still)
        result["end_fused_deg"] = off(still[-1]["firmware"], still[-1]["accel"])
        result["end_dead_deg"] = off(still[-1]["dead"], still[-1]["accel"])
        print(f"held still for {len(still) * block_s:.1f} s in all: there the accelerometer is right, and the gyro "
              f"with it is off by {result['fused_deg']:.1f} deg at most ({result['end_fused_deg']:.1f} the last "
              f"time), the gyro alone by {result['dead_deg']:.1f} at most ({result['end_dead_deg']:.1f} the last "
              f"time)", file=out)
    else:
        print("never held still long enough to compare with the accelerometer", file=out)
    return result


def report_attitude_of_hop(recording, out):
    rows = attitude(recording)
    if not rows:
        return {}
    block_s = rows[0]["t"]
    print("angles from level, degrees (roll pitch):", file=out)
    print("   time   accelerometer   gyro with it    gyro alone     weight", file=out)
    step = max(1, round(HOP_STEP_S / block_s))
    for row in rows[step - 1::step]:
        label = "  settling" if row["phase"] & SETTLE else "  holding" if row["phase"] & FREE else ""
        print(f"  {row['t']:5.2f}    {pair(row['accel'])}    {pair(row['firmware'])}   {pair(row['dead'])}"
              f"       {row['norm']:5.2f}{label}", file=out)
    replay = max(off(row["fused"], row["firmware"]) for row in rows)
    print(f"the drone's own figure and its replay here agree within {replay:.2f} deg", file=out)
    flying = [row for row in rows if row["phase"] & FREE and not row["phase"] & 0x8C and row["accel"] is not None]
    result = {"replay_deg": replay, "height": report_height(rows, HOP_STEP_S, out),
              "position": report_position(rows, HOP_STEP_S, out, recording),
              "climb": report_climb(rows, HOP_STEP_S, out, recording)}
    if flying:
        seen = [sum(row["accel"][axis] for row in flying) / len(flying) for axis in range(2)]
        held = [sum(row["firmware"][axis] for row in flying) / len(flying) for axis in range(2)]
        result["flying_accel_deg"] = seen
        print(f"at the top, for {len(flying) * block_s:.2f} s: the accelerometer reads roll {seen[0]:+.1f} pitch "
              f"{seen[1]:+.1f} on average, the angle held was roll {held[0]:+.1f} pitch {held[1]:+.1f}", file=out)
    before, after = recording["stand"], recording["stand_after"]
    settled = [row for row in rows if row["phase"] & SETTLE]
    quiet = settled and max(row["moving"] for row in settled[len(settled) // 2:]) < 20.0
    print(f"standing before: roll {before[0]:+.1f} pitch {before[1]:+.1f}; back on the floor: roll {after[0]:+.1f} "
          f"pitch {after[1]:+.1f}" + ("" if quiet else " (still moving when it was measured, do not trust it)"),
          file=out)
    result["landing"] = {}
    flown_at = round(recording["flight_gain"], 2)
    for gain in sorted(set(TRIED_GAINS) | {flown_at}):
        end = attitude(recording, gain)[-1]
        result["landing"][gain] = (end["fused"][0] - after[0], end["fused"][1] - after[1])
    print("how far off the angle is once landed, against the accelerometer at rest (roll pitch):", file=out)
    for gain, (roll, pitch) in result["landing"].items():
        name = "gyro alone" if gain == 0 else f"pulled at {gain:.1f} /s in flight"
        flown = "   <- this flight" if gain == flown_at else ""
        print(f"  {name:28} {roll:+5.1f} {pitch:+5.1f}{flown}", file=out)
    return result


def report_hop(recording, out=sys.stdout):
    if recording.get("kind") != "hop":
        raise ValueError("not a recording of the hop test")
    samples = [sample for sample in recording["samples"] if not sample[3] & SETTLE]
    if not samples:
        raise ValueError("nothing recorded")
    dt = 1.0 / recording["rate_hz"]
    scale = recording["units_per_dps"]
    bias = recording["bias"]
    planned_s = (recording["pre_ms"] + recording["pulse_ms"] + recording["rest_ms"]) / 1000.0
    lasted_s = len(samples) * dt
    cut = recording.get("cut", lasted_s < planned_s - 0.05)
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
    result = {"cut": cut, "furthest_deg": furthest, "lasted_s": lasted_s}
    result["attitude"] = report_attitude_of_hop(recording, out)
    return result


HOP_STEP_S = 0.25


if __name__ == "__main__":
    default = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hold_last.json")
    with open(sys.argv[1] if len(sys.argv) > 1 else default) as f:
        loaded = json.load(f)
    {"hop": report_hop, "att": report_att}.get(loaded.get("kind"), report)(loaded)
