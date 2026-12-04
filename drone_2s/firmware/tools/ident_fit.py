#!/usr/bin/env python3
"""
Turns an identification recording into a model of the drone, a mixer and PID
gains.

  python3 tools/ident_fit.py tools/ident_last.json   analyse a saved recording
  python3 tools/ident_fit.py --selftest              check the fit on simulated data

The recording (bench.cpp, "ident") holds the gyro at a steady rate while each
motor in turn is stepped +delta then -delta around a base duty, the drone hung
by a string. It also holds the duty of each motor at every sample, since a
damper on the gyro moves them all during the run; a recording without them is
taken to have followed the doublets exactly.

Model, per gyro axis a, with u_m the duty of motor m away from base and x_m
the same after the motor's lag:

    x_m' = (u_m(t - delay) - x_m) / tau
    rate_a = sum_m (K[a][m] * integral(x_m) + J[a][m] * x_m)
             - w2[a] * integral(angle_a) - c[a] * angle_a + (a0 + a1 * t)

K, in deg/s^2 per duty unit, is the thrust (or, in yaw, the drag) of the
propeller. J, in deg/s per duty unit, is fitted in yaw only: the frame takes
the opposite of what the rotor gains in spin, at once. The w2 and c terms are
the string's: hung, the drone is a pendulum, and swings back a few times a
second. They are fitted so as not to be mistaken for the motors, and dropped
afterwards, since nothing holds the drone in flight. a0 + a1 * t, fitted anew
on each doublet, takes the gyro's bias and whatever else pushes steadily.
tau and delay are shared by the four motors and chosen on roll and pitch;
delay includes the gyro's low-pass and the loop, since it is seen through them.

Standard library only.
"""

import json
import math
import random
import sys
from operator import mul

STATE_PLUS = 1
STATE_MINUS = 2
PRE_MS = 40
RAMP_MS = 300
BIAS_SAMPLES = 40
COARSE_TAUS_MS = range(10, 130, 10)
COARSE_DELAYS_MS = range(0, 44, 4)
PHASE_MARGIN_DEG = 60.0
D_FILTER_DIVIDER = 8.0
GYRO_CUTOFF_HZ = 50.0
GYRO_FILTER_DELAY_S = math.sqrt(2.0) / (2.0 * math.pi * GYRO_CUTOFF_HZ)
LOOP_HZ = 500.0
YAW = 2


def solve(matrix, vector):
    n = len(vector)
    rows = [list(matrix[i]) + [vector[i]] for i in range(n)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(rows[r][col]))
        if abs(rows[pivot][col]) < 1e-12:
            return None
        rows[col], rows[pivot] = rows[pivot], rows[col]
        scale = rows[col][col]
        rows[col] = [value / scale for value in rows[col]]
        for r in range(n):
            if r != col and rows[r][col] != 0.0:
                factor = rows[r][col]
                rows[r] = [a - factor * b for a, b in zip(rows[r], rows[col])]
    return [rows[i][n] for i in range(n)]


def invert(matrix):
    n = len(matrix)
    columns = []
    for i in range(n):
        column = solve(matrix, [1.0 if j == i else 0.0 for j in range(n)])
        if column is None:
            return None
        columns.append(column)
    return [[columns[c][r] for c in range(n)] for r in range(n)]


def lagged(command, dt, tau, delay_steps):
    x = 0.0
    total = 0.0
    xs, integrals = [], []
    alpha = min(1.0, dt / tau)
    first = command[0]
    for i in range(len(command)):
        u = command[i - delay_steps] if i >= delay_steps else first
        previous = x
        x += (u - x) * alpha
        total += 0.5 * (previous + x) * dt
        xs.append(x)
        integrals.append(total)
    return xs, integrals


def cumulative(values, dt):
    total = 0.0
    out = [0.0]
    for previous, value in zip(values, values[1:]):
        total += 0.5 * (previous + value) * dt
        out.append(total)
    return out


def dot(a, b):
    return sum(map(mul, a, b))


def prepare(recording):
    rate = recording["rate_hz"]
    dt = 1.0 / rate
    base = recording["base"]
    delta = recording["delta"]
    samples = recording["samples"]
    scale = recording["units_per_dps"]

    if samples and len(samples[0]) >= 8:
        duties = [[sample[4 + m] - base for sample in samples] for m in range(4)]
    else:
        duties = [[] for _ in range(4)]
        for n, sample in enumerate(samples):
            phase = sample[3]
            state = (phase >> 2) & 3
            for m in range(4):
                if phase & 0x80:
                    duties[m].append(int(base * n * 1000.0 / rate / RAMP_MS) - base)
                elif m == phase & 3 and state in (STATE_PLUS, STATE_MINUS):
                    duties[m].append(delta if state == STATE_PLUS else -delta)
                else:
                    duties[m].append(0)

    bias = recording.get("bias")
    if bias is None:
        still = samples[:BIAS_SAMPLES]
        bias = [sum(sample[axis] for sample in still) / len(still) / scale for axis in range(3)]
    rates = [[sample[axis] / scale - bias[axis] for sample in samples] for axis in range(3)]
    angles = [cumulative(series, dt) for series in rates]
    swings = [cumulative(series, dt) for series in angles]

    pre = int(PRE_MS / 1000.0 * rate)
    starts = []
    previous_state = 0
    for i, sample in enumerate(samples):
        state = (sample[3] >> 2) & 3 if not sample[3] & 0x80 else 0
        if state == STATE_PLUS and previous_state != STATE_PLUS and i >= pre:
            starts.append(i)
        previous_state = state
    spans = []
    for k, start in enumerate(starts):
        end = starts[k + 1] - pre if k + 1 < len(starts) else len(samples)
        count = end - (start - pre)
        centred = [(i - (count - 1) / 2.0) * dt for i in range(count)]
        spans.append({"from": start - pre, "to": end, "motor": samples[start][3] & 3, "times": centred,
                      "spread": dot(centred, centred)})
    return {"dt": dt, "duties": duties, "rates": rates, "angles": angles, "swings": swings, "spans": spans,
            "bias": bias}


def detrend(values, spans):
    out = []
    for span in spans:
        part = values[span["from"]:span["to"]]
        mean = sum(part) / len(part)
        slope = dot(span["times"], part) / span["spread"]
        out.extend(v - mean - slope * t for v, t in zip(part, span["times"]))
    return out


def least_squares(columns, target):
    n = len(columns)
    matrix = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(i, n):
            matrix[i][j] = matrix[j][i] = dot(columns[i], columns[j])
    vector = [dot(column, target) for column in columns]
    solution = solve(matrix, vector)
    if solution is None:
        return None, float("inf")
    return solution, dot(target, target) - dot(solution, vector)


def motor_columns(data, spans, tau, delay_steps):
    states, integrals = [], []
    for duty in data["duties"]:
        x, integral = lagged(duty, data["dt"], tau, delay_steps)
        states.append(detrend(x, spans))
        integrals.append(detrend(integral, spans))
    return states, integrals


def fit(recording):
    data = prepare(recording)
    spans = data["spans"]
    if not spans:
        raise ValueError("no doublet in the recording")
    dt = data["dt"]
    targets = [detrend(data["rates"][axis], spans) for axis in range(3)]
    string = [[detrend(data["swings"][axis], spans), detrend(data["angles"][axis], spans)] for axis in range(3)]
    totals = [dot(target, target) for target in targets]

    def columns_for(axis, states, integrals):
        return integrals + (states if axis == YAW else []) + string[axis]

    def score(tau_ms, delay_ms):
        states, integrals = motor_columns(data, spans, tau_ms / 1000.0, int(round(delay_ms / 1000.0 / dt)))
        return sum(least_squares(columns_for(axis, states, integrals), targets[axis])[1] / totals[axis]
                   for axis in range(2))

    step_ms = dt * 1000.0
    tried = {}
    for tau_ms in COARSE_TAUS_MS:
        for delay_ms in COARSE_DELAYS_MS:
            tried[(tau_ms, delay_ms)] = score(tau_ms, delay_ms)
    tau_ms, delay_ms = min(tried, key=tried.get)
    for fine_tau in range(max(4, tau_ms - 8), tau_ms + 10, 2):
        for fine_delay in (delay_ms - step_ms, delay_ms, delay_ms + step_ms):
            if fine_delay >= 0 and (fine_tau, fine_delay) not in tried:
                tried[(fine_tau, fine_delay)] = score(fine_tau, fine_delay)
    tau_ms, delay_ms = min(tried, key=tried.get)

    states, integrals = motor_columns(data, spans, tau_ms / 1000.0, int(round(delay_ms / 1000.0 / dt)))
    k = [[0.0] * 4 for _ in range(3)]
    j = [0.0] * 4
    swing_hz, explained = [], []
    spread = [[0.0] * 4 for _ in range(3)]
    offsets = []
    position = 0
    for span in spans:
        offsets.append(position)
        position += span["to"] - span["from"]
    offsets.append(position)
    rounds = len(spans) // 4
    for axis in range(3):
        columns = columns_for(axis, states, integrals)
        solution, sse = least_squares(columns, targets[axis])
        if solution is None:
            raise ValueError("the recording does not separate the motors")
        k[axis] = solution[:4]
        if axis == YAW:
            j = solution[4:8]
        restoring = -solution[-2]
        swing_hz.append(math.sqrt(restoring) / 2 / math.pi if restoring > 0 else 0.0)
        explained.append(1.0 - sse / totals[axis] if totals[axis] > 0 else 0.0)

        rest = [y - sum(c * column[i] for c, column in zip(solution[4:], columns[4:]))
                for i, y in enumerate(targets[axis])]
        found = []
        for r in range(rounds):
            a, b = offsets[4 * r], offsets[4 * r + 4]
            part, _ = least_squares([column[a:b] for column in integrals], rest[a:b])
            if part is not None:
                found.append(part)
        if len(found) > 1:
            spread[axis] = [(max(f[m] for f in found) - min(f[m] for f in found)) / 2 for m in range(4)]

    return {
        "tau_s": tau_ms / 1000.0,
        "delay_s": delay_ms / 1000.0,
        "K": k,
        "K_spread": spread,
        "J_yaw": j,
        "swing_hz": swing_hz,
        "explained": explained,
        "doublets_per_motor": rounds,
        "bias": data["bias"],
    }


def mixer(model):
    k = model["K"]
    inverse = invert([k[0], k[1], k[2], [1.0, 1.0, 1.0, 1.0]])
    if inverse is None:
        return None
    return [[inverse[motor][axis] for motor in range(4)] for axis in range(3)]


def tune(model):
    tau = model["tau_s"]
    lead = tau
    smooth = tau / D_FILTER_DIVIDER
    delay = model["delay_s"] + 0.5 / LOOP_HZ + GYRO_FILTER_DELAY_S

    def phase(w):
        return (-90.0 - math.degrees(math.atan(w * tau)) + math.degrees(math.atan(w * lead))
                - math.degrees(math.atan(w * smooth)) - math.degrees(w * delay))

    low, high = 0.1, 2000.0
    for _ in range(60):
        mid = math.sqrt(low * high)
        if phase(mid) > -180.0 + PHASE_MARGIN_DEG:
            low = mid
        else:
            high = mid
    crossover = low
    rate_p = (crossover * math.sqrt(1.0 + (crossover * tau) ** 2) * math.sqrt(1.0 + (crossover * smooth) ** 2)
              / math.sqrt(1.0 + (crossover * lead) ** 2))
    return {
        "crossover_rad_s": crossover,
        "rate_p": rate_p,
        "rate_i": rate_p * crossover / 8.0,
        "rate_d": rate_p * lead,
        "d_filter_s": smooth,
        "angle_p": crossover / 4.0,
    }


def report(recording, out=sys.stdout):
    model = fit(recording)
    p = lambda *a: print(*a, file=out, flush=True)
    damped = "damper on" if any(recording.get("damp", [])) else "no damper"
    p(f"recording: {len(recording['samples'])} samples at {recording['rate_hz']} Hz, base {recording['base']}, "
      f"delta {recording['delta']}, {damped}, battery {recording['battery']:.2f} V, "
      f"{recording.get('late', 0)} late wake-ups")
    p(f"model: motor lag {model['tau_s'] * 1000:.0f} ms, delay {model['delay_s'] * 1000:.0f} ms, "
      f"{model['doublets_per_motor']} doublets per motor")
    p("effect of each motor, deg/s^2 per duty unit (+- half the spread between rounds):")
    p("           motor 1        motor 2        motor 3        motor 4     explained   swing on the string")
    for axis, name in enumerate("xyz"):
        cells = "  ".join(f"{model['K'][axis][m]:+7.1f} +-{model['K_spread'][axis][m]:4.1f}" for m in range(4))
        swing = f"{model['swing_hz'][axis]:.1f} Hz" if model["swing_hz"][axis] > 0 else "none"
        p(f"  gyro {name}  {cells}   {model['explained'][axis] * 100:5.1f} %     {swing}")
    p("rotor reaction in yaw, deg/s per duty unit:  " +
      "  ".join(f"m{m + 1} {model['J_yaw'][m]:+.2f}" for m in range(4)))

    mix = mixer(model)
    if mix is None:
        p("mixer: the four motors do not span the three axes, nothing can be derived")
        return model, None, None
    p("mixer, duty change per 1000 deg/s^2 wanted on an axis:")
    for axis, name in enumerate("xyz"):
        p(f"  axis {name}  " + "  ".join(f"m{m + 1} {mix[axis][m] * 1000:+6.2f}" for m in range(4)))
    gains = tune(model)
    p(f"gains for a {PHASE_MARGIN_DEG:.0f} deg phase margin: crossover {gains['crossover_rad_s']:.1f} rad/s "
      f"({gains['crossover_rad_s'] / 2 / math.pi:.1f} Hz)")
    p(f"  rate P {gains['rate_p']:.1f} /s, rate I {gains['rate_i']:.0f} /s^2, rate D {gains['rate_d']:.2f} "
      f"(low-pass {gains['d_filter_s'] * 1000:.0f} ms), angle P {gains['angle_p']:.1f} /s")
    weakest = min(model["explained"][:2])
    if weakest < 0.5:
        p(f"WARNING: the model explains only {weakest * 100:.0f} % of roll or pitch: "
          "do not fly on these numbers")
    return model, mix, gains


def simulate(k, j_yaw, tau, delay, noise_dps, swing_hz=(0.0, 0.0, 0.0), damp=(0.0, 0.0, 0.0), seed=1):
    rng = random.Random(seed)
    rate, base, delta, pulse_ms, rounds = 500, 55, 15, 80, 4
    rests_ms = [180, 300, 220, 260]
    dt = 1.0 / rate
    ramp, settle = int(RAMP_MS / 1000.0 * rate), int(0.7 * rate)
    signs = [[1, -1, 1, -1], [1, 1, -1, -1], [1, -1, -1, 1]]
    bias = [3.0, -1.0, 0.5]
    plan = []
    for n in range(ramp):
        plan.append((0x80, [base * n // ramp - base] * 4))
    plan.extend([(0, [0] * 4)] * settle)
    for r in range(rounds):
        for motor in range(4):
            pulse = pulse_ms * rate // 1000
            rest = rests_ms[(r + motor) % 4] * rate // 1000
            for state, count in ((1, pulse), (2, pulse), (0, rest)):
                step = [0] * 4
                step[motor] = delta if state == 1 else -delta if state == 2 else 0
                plan.extend([(motor | state << 2, step)] * count)
    delay_steps = int(round(delay / dt))
    x = [float(-base)] * 4
    turning = [0.0] * 3
    angle = [0.0] * 3
    w2 = [(2 * math.pi * f) ** 2 for f in swing_hz]
    history = []
    samples = []
    measured = [0.0] * 3
    for phase, step in plan:
        duty = []
        for m in range(4):
            correction = sum(signs[axis][m] * damp[axis] * measured[axis] for axis in range(3))
            correction = 0.0 if phase & 0x80 else max(-20.0, min(20.0, correction))
            duty.append(max(0, min(128, int(round(base + step[m] - correction)))))
        history.append([d - base for d in duty])
        u = history[-1 - delay_steps] if len(history) > delay_steps else history[0]
        for m in range(4):
            x[m] += (u[m] - x[m]) * dt / tau
        true = []
        for axis in range(3):
            turning[axis] += (sum(k[axis][m] * x[m] for m in range(4)) - w2[axis] * angle[axis]) * dt
            value = turning[axis] + (sum(j_yaw[m] * (x[m] + base) for m in range(4)) if axis == YAW else 0.0)
            angle[axis] += value * dt
            true.append(value)
        noisy = [true[a] + bias[a] + rng.gauss(0, noise_dps) for a in range(3)]
        measured = [noisy[a] - bias[a] for a in range(3)]
        samples.append([int(round(noisy[a] * 20)) for a in range(3)] + [phase] + duty)
    return {"rate_hz": rate, "units_per_dps": 20.0, "base": base, "delta": delta, "pulse_ms": pulse_ms,
            "rest_ms": 240, "battery": 7.5, "late": 0, "bias": bias, "damp": list(damp), "samples": samples}


def selftest():
    truth = [[+16.0, -12.0, +15.0, -17.0],
             [+17.0, +12.0, -16.0, -18.0],
             [+7.0, -5.0, -8.0, +6.0]]
    reaction = [+1.0, -0.9, -1.1, +1.0]
    tau, delay = 0.040, 0.008
    model, mix, gains = report(simulate(truth, reaction, tau, delay, noise_dps=2.0, swing_hz=(2.4, 1.2, 0.0),
                                        damp=(0.08, 0.08, 0.15)))
    worst = max(abs(model["K"][a][m] - truth[a][m]) / abs(truth[a][m]) for a in range(3) for m in range(4))
    worst_j = max(abs(model["J_yaw"][m] - reaction[m]) / abs(reaction[m]) for m in range(4))
    ok = (worst < 0.15 and worst_j < 0.15 and abs(model["tau_s"] - tau) <= 0.010
          and abs(model["delay_s"] - delay) <= 0.006)
    print(f"selftest: K within {worst * 100:.1f} % of the truth, the rotor reaction within {worst_j * 100:.1f} %, "
          f"tau {model['tau_s'] * 1000:.0f} ms for {tau * 1000:.0f}, delay {model['delay_s'] * 1000:.0f} ms for "
          f"{delay * 1000:.0f}: {'PASS' if ok else 'FAIL'}")
    return ok


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--selftest":
        sys.exit(0 if selftest() else 1)
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    with open(sys.argv[1]) as f:
        report(json.load(f))
