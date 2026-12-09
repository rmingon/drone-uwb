#!/usr/bin/env python3

import json
import math
import os
import socket
import threading
import time

PORT = 7051
MAX_AGE_S = 0.2
MAX_JUMP_M = 0.2
MAX_BLUR_DB = 9.0
JUMP_MEMORY_S = 0.5
HELLO_WAIT_S = 7.0
SURVEY_MAX_S = 20.0
SURVEY_MIN_MEASURES = 4
SURVEY_MAX_BLUR_DB = 6.5
PAIRS = ((1, 2), (1, 3), (2, 3))


def layout(d12, d13, d23, mirror=False):
    x3 = (d13 ** 2 - d23 ** 2 + d12 ** 2) / (2 * d12)
    y3 = math.sqrt(max(0.0, d13 ** 2 - x3 ** 2))
    return {1: (0.0, 0.0), 2: (d12, 0.0), 3: (x3, -y3 if mirror else y3)}


def solve(anchors, ranges):
    (x1, y1), (x2, y2), (x3, y3) = anchors[1], anchors[2], anchors[3]
    r1, r2, r3 = ranges[1], ranges[2], ranges[3]
    a11, a12 = 2 * (x2 - x1), 2 * (y2 - y1)
    a21, a22 = 2 * (x3 - x1), 2 * (y3 - y1)
    b1 = r1 ** 2 - r2 ** 2 + x2 ** 2 + y2 ** 2 - x1 ** 2 - y1 ** 2
    b2 = r1 ** 2 - r3 ** 2 + x3 ** 2 + y3 ** 2 - x1 ** 2 - y1 ** 2
    det = a11 * a22 - a12 * a21
    x = (b1 * a22 - a12 * b2) / det
    y = (a11 * b2 - a21 * b1) / det
    return x, y, r1 ** 2 - (x - x1) ** 2 - (y - y1) ** 2


def anchors_path():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "anchors.json")


def load_plan():
    with open(anchors_path()) as f:
        return json.load(f)


def save_plan(plan):
    with open(anchors_path(), "w") as f:
        json.dump(plan, f)


def distances_of(plan):
    return [plan["d12"], plan["d13"], plan["d23"]]


def makes_triangle(distances):
    return 2 * max(distances) < sum(distances)


def save_distances(distances):
    plan = load_plan()
    plan.setdefault("heading_for", distances_of(plan))
    plan["d12"], plan["d13"], plan["d23"] = (round(d, 3) for d in distances)
    save_plan(plan)
    return plan


def save(positions, name):
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), f"{name}_last_uwb.json")
    with open(path, "w") as f:
        json.dump({"anchors": {str(a): list(p) for a, p in positions.anchors.items()}, "ranges": positions.ranges,
                   "solved": positions.solved, "dropped": positions.dropped, "blurred": positions.blurred}, f)
    return path


def gap_m(z2):
    return math.sqrt(max(0.0, z2))


def floor_gap(positions, seconds):
    since = time.time() - seconds
    gaps = sorted(gap_m(row[3]) for row in positions.solved if row[0] >= since)
    return gaps[len(gaps) // 2] if gaps else None


def heights(positions, floor, since, until, step_s):
    out = []
    at = since
    while at < until:
        z2 = sorted(row[3] for row in positions.solved if at <= row[0] < at + step_s)
        out.append(floor - gap_m(z2[len(z2) // 2]) if z2 else None)
        at += step_s
    return out


def links(positions, seconds):
    since = time.time() - seconds
    out = {}
    for anchor in positions.anchors:
        rows = [r for r in positions.ranges if r[1] == anchor and r[0] >= since and r[3] is not None
                and r[4] is not None]
        out[anchor] = (len(rows), sum(r[3] - r[4] for r in rows) / len(rows) if rows else None)
    return out


GRAVITY = 9.81
HEADING_DELAY_S = 0.06
HEADING_REST_BLOCKS = 30
HEADING_MIN_MOVE_M = 0.25
HEADING_MAX_MISFIT_M = 0.08
HEADING_MAX_TURN_DEG = 15.0
HEADING_SMOOTH_S = 0.25
HEADING_MOVING_MPS = 0.10
HEADING_JOIN_S = 0.3
HEADING_MAX_BEND = 0.15
HEADING_MAX_OFF_SQUARE_DEG = 30.0
PROBE_DELAYS_S = (0.06,)
PROBE_MIN_POSITIONS = 30
PROBE_MIN_SCALE = 0.5
PROBE_MAX_SCALE = 1.6
PROBE_MAX_MISFIT_M = 0.06
PROBE_MIN_GAIN = 1.2
PROBE_MIN_MIRROR_GAIN = 1.2
SETTLING = 0x20


def least_squares(columns, values):
    n = len(columns)
    m = [[sum(a * b for a, b in zip(columns[i], columns[j])) for j in range(n)]
         + [sum(a * b for a, b in zip(columns[i], values))] for i in range(n)]
    for i in range(n):
        pivot = max(range(i, n), key=lambda row: abs(m[row][i]))
        m[i], m[pivot] = m[pivot], m[i]
        for row in range(n):
            if row != i:
                factor = m[row][i] / m[i][i]
                m[row] = [a - factor * b for a, b in zip(m[row], m[i])]
    return [m[i][n] / m[i][i] for i in range(n)]


def heading_from(recording):
    dt = recording["attitude_every"] / recording["rate_hz"]
    rows = recording["attitude_samples"]
    per_g = recording["units_per_g"]
    rest = rows[:HEADING_REST_BLOCKS]
    zero = [sum(row[k] for row in rest) / len(rest) for k in range(2)]
    felt = []
    for k in range(2):
        speed = place = 0.0
        path = []
        for row in rows:
            speed += (row[k] - zero[k]) / per_g * GRAVITY * dt
            place += speed * dt
            path.append(place)
        felt.append(path)
    shift = round(HEADING_DELAY_S / dt)
    n = len(rows) - shift
    seen = [[rows[i + shift][6 + k] / 1000.0 for i in range(n)] for k in range(2)]
    middle = [sorted(seen[k])[n // 2] for k in range(2)]
    kept = [i for i in range(n) if rows[i + shift][8] >= 0 and abs(seen[0][i] - middle[0]) < 1.0
            and abs(seen[1][i] - middle[1]) < 1.0]
    if len(kept) < n // 2:
        return None
    mix = []
    misfit = 0.0
    for k in range(2):
        columns = [[felt[0][i] for i in kept], [felt[1][i] for i in kept], [1.0] * len(kept),
                   [i * dt for i in kept], [(i * dt) ** 2 for i in kept]]
        values = [seen[k][i] for i in kept]
        found = least_squares(columns, values)
        mix.append(found[:2])
        misfit += sum((sum(c[j] * f for c, f in zip(columns, found)) - values[j]) ** 2 for j in range(len(kept)))
    det = mix[0][0] * mix[1][1] - mix[0][1] * mix[1][0]
    mirror = det < 0
    a, b, c, d = mix[0][0], mix[0][1], mix[1][0], mix[1][1]
    if mirror:
        c, d = -c, -d
    turned = 0.0
    for sample in recording["samples"]:
        turned += (sample[2] / recording["units_per_dps"] - recording["bias"][2]) / recording["rate_hz"]
    return {"mirror": mirror, "heading_deg": math.degrees(math.atan2(c - b, a + d)),
            "scale": math.sqrt(abs(det)), "misfit_m": math.sqrt(misfit / (2 * len(kept))),
            "moved_m": max(max(seen[k][i] for i in kept) - min(seen[k][i] for i in kept) for k in range(2)),
            "turned_deg": turned}


def turn_deg(a, b):
    return (b - a + 180.0) % 360.0 - 180.0


def pushes_from(recording):
    dt = recording["attitude_every"] / recording["rate_hz"]
    rows = [row for row in recording["attitude_samples"] if row[8] >= 0]
    n = len(rows)
    half = max(1, round(HEADING_SMOOTH_S / dt))
    smooth = []
    for i in range(n):
        window = rows[max(0, i - half):i + half + 1]
        smooth.append([sorted(row[6 + k] for row in window)[len(window) // 2] / 1000.0 for k in range(2)])
    moving = []
    for i in range(n):
        a, b = smooth[max(0, i - half)], smooth[min(n - 1, i + half)]
        moving.append(math.hypot(b[0] - a[0], b[1] - a[1]) / (2 * half * dt) > HEADING_MOVING_MPS)
    runs = []
    for i in range(n):
        if not moving[i]:
            continue
        if runs and (i - runs[-1][1]) * dt <= HEADING_JOIN_S:
            runs[-1][1] = i
        else:
            runs.append([i, i])
    pushes = []
    for first, last in runs:
        a, b = smooth[max(0, first - half)], smooth[min(n - 1, last + half)]
        along = (b[0] - a[0], b[1] - a[1])
        length = math.hypot(*along)
        if length < HEADING_MIN_MOVE_M:
            continue
        bend = max(abs((p[0] - a[0]) * along[1] - (p[1] - a[1]) * along[0]) / length for p in smooth[first:last + 1])
        pushes.append({"length_m": length, "toward_deg": math.degrees(math.atan2(along[1], along[0])),
                       "bend": bend / length, "from_s": first * dt, "to_s": last * dt})
    return pushes


def heading_from_pushes(recording, mirror):
    pushes = pushes_from(recording)
    if not pushes:
        return None
    first = pushes[0]
    second = pushes[1] if len(pushes) > 1 else None
    turn = turn_deg(first["toward_deg"], second["toward_deg"]) if second else None
    square = turn is not None and abs(abs(turn) - 90.0) <= HEADING_MAX_OFF_SQUARE_DEG
    if square:
        mirror = turn < 0
    heading = -first["toward_deg"] if mirror else first["toward_deg"]
    if square:
        heading += turn_deg(heading, (-second["toward_deg"] if mirror else second["toward_deg"]) - 90.0) / 2
    turned = 0.0
    for sample in recording["samples"]:
        turned += (sample[2] / recording["units_per_dps"] - recording["bias"][2]) / recording["rate_hz"]
    return {"mirror": bool(mirror), "heading_deg": turn_deg(0.0, heading), "first": first, "second": second,
            "turn_deg": turn, "square": square, "turned_deg": turned}


def without_trend(times, values):
    found = least_squares([[1.0] * len(times), times, [t * t for t in times]], values)
    return [v - found[0] - found[1] * t - found[2] * t * t for t, v in zip(times, values)], found[2]


def heading_from_flight(recording):
    dt = recording["attitude_every"] / recording["rate_hz"]
    rows = recording["attitude_samples"]
    per_deg = recording["units_per_deg"]
    first = math.ceil(recording["pre_ms"] / 1000.0 / dt)
    flown_s = sum(1 for sample in recording["samples"] if not sample[3] & SETTLING) / recording["rate_hz"]
    last = min(len(rows), int((recording["pre_ms"] + recording["pulse_ms"]) / 1000.0 / dt), int(flown_s / dt))
    felt = []
    speed = [0.0, 0.0]
    place = [0.0, 0.0]
    for row in rows[first:last]:
        felt.append(list(place))
        push = (GRAVITY * math.radians(row[4] / per_deg), -GRAVITY * math.radians(row[3] / per_deg))
        for k in range(2):
            place[k] += speed[k] * dt + 0.5 * push[k] * dt * dt
            speed[k] += push[k] * dt
    fresh = [i for i in range(max(first, 1), last)
             if rows[i][8] >= 0 and (rows[i][6], rows[i][7]) != (rows[i - 1][6], rows[i - 1][7])]
    best = None
    for delay in PROBE_DELAYS_S:
        shift = round(delay / dt)
        kept = [i for i in fresh if i - shift >= first]
        if len(kept) < PROBE_MIN_POSITIONS:
            continue
        times = [(i - shift - first) * dt for i in kept]
        fx, fx2 = without_trend(times, [felt[i - shift - first][0] for i in kept])
        fy, fy2 = without_trend(times, [felt[i - shift - first][1] for i in kept])
        sx, sx2 = without_trend(times, [rows[i][6] / 1000.0 for i in kept])
        sy, sy2 = without_trend(times, [rows[i][7] / 1000.0 for i in kept])
        size_felt = sum(a * a + b * b for a, b in zip(fx, fy))
        size_seen = sum(a * a + b * b for a, b in zip(sx, sy))
        if size_felt == 0:
            continue
        ways = []
        for mirror in (False, True):
            sign = -1.0 if mirror else 1.0
            cross = sum(a * sign * d - b * c for a, b, c, d in zip(fx, fy, sx, sy))
            dot = sum(a * c + b * sign * d for a, b, c, d in zip(fx, fy, sx, sy))
            match = math.hypot(cross, dot)
            heading = math.atan2(cross, dot)
            left = [2 * sx2 - 2 * (math.cos(heading) * fx2 - math.sin(heading) * fy2),
                    2 * sign * sy2 - 2 * (math.sin(heading) * fx2 + math.cos(heading) * fy2)]
            ways.append({"mirror": mirror, "heading_deg": math.degrees(heading), "scale": match / size_felt,
                         "misfit_m": math.sqrt(max(0.0, size_seen + size_felt - 2 * match) / (2 * len(kept))),
                         "pushed_mps2": (math.cos(heading) * left[0] + math.sin(heading) * left[1],
                                         math.cos(heading) * left[1] - math.sin(heading) * left[0])})
        ways.sort(key=lambda way: way["misfit_m"])
        found = dict(ways[0], other_misfit_m=ways[1]["misfit_m"], delay_s=delay, positions=len(kept),
                     trend_misfit_m=math.sqrt(size_seen / (2 * len(kept))),
                     moved_m=math.sqrt(max(a * a + b * b for a, b in zip(sx, sy))))
        if best is None or found["misfit_m"] < best["misfit_m"]:
            best = found
    if best is None:
        return None
    best["level_deg"] = (best["pushed_mps2"][1] / GRAVITY * 57.29578, -best["pushed_mps2"][0] / GRAVITY * 57.29578)
    best["sure"] = (PROBE_MIN_SCALE <= best["scale"] <= PROBE_MAX_SCALE and best["misfit_m"] <= PROBE_MAX_MISFIT_M
                    and best["trend_misfit_m"] >= PROBE_MIN_GAIN * best["misfit_m"]
                    and best["other_misfit_m"] >= PROBE_MIN_MIRROR_GAIN * best["misfit_m"])
    return best


def save_heading(mirror, heading_deg):
    plan = load_plan()
    plan["mirror"] = bool(mirror)
    plan["heading_deg"] = round(heading_deg, 1)
    plan["heading_for"] = distances_of(plan)
    save_plan(plan)


class Positions:
    def __init__(self, on_position, raw=False):
        plan = load_plan()
        self.raw = raw
        self.mirror = False if raw else plan.get("mirror", False)
        self.anchors = layout(*distances_of(plan), self.mirror)
        heading = 0.0 if raw else math.radians(plan.get("heading_deg", 0.0))
        self.cos, self.sin = math.cos(heading), math.sin(heading)
        self.on_position = on_position
        self.address = {}
        self.last = {}
        self.doubted = {}
        self.ranges = []
        self.peers = []
        self.solved = []
        self.dropped = 0
        self.blurred = 0
        self.count = 0
        self.running = True
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("", PORT))
        self.sock.settimeout(0.2)

    def start(self):
        threading.Thread(target=self._listen, daemon=True).start()

    def wait_ready(self, timeout_s=HELLO_WAIT_S):
        end = time.time() + timeout_s
        while time.time() < end:
            if self.count > 0:
                return True
            time.sleep(0.1)
        return False

    def mutual(self, since):
        found = {}
        for pair in PAIRS:
            values = sorted(r[3] for r in self.peers if r[0] >= since and (r[1], r[2]) in (pair, pair[::-1]))
            found[pair] = (len(values), values[len(values) // 2] if values else None)
        return found

    def place_anchors(self, distances):
        self.anchors = layout(*distances, self.mirror)

    def _believed(self, anchor, now, value):
        before = self.last.get(anchor)
        if before is None or now - before[0] > JUMP_MEMORY_S or abs(value - before[1]) <= MAX_JUMP_M:
            self.doubted.pop(anchor, None)
            return True
        doubt = self.doubted.get(anchor)
        if doubt is not None and now - doubt[0] <= JUMP_MEMORY_S and abs(value - doubt[1]) <= MAX_JUMP_M:
            self.doubted.pop(anchor, None)
            return True
        self.doubted[anchor] = (now, value)
        return False

    def _listen(self):
        while self.running:
            try:
                data, source = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            try:
                message = json.loads(data.decode(errors="replace"))
            except ValueError:
                continue
            kind = message.get("type")
            if kind == "anchor":
                self.address[source[0]] = message["data"].get("address")
            elif kind == "peer":
                anchor, peer = self.address.get(source[0]), message["data"].get("address")
                rx, fp = message["data"].get("rx_power"), message["data"].get("fp_power")
                clear = rx is None or fp is None or rx - fp <= SURVEY_MAX_BLUR_DB
                if anchor in self.anchors and peer in self.anchors and anchor != peer and clear:
                    self.peers.append([time.time(), anchor, peer, message["data"]["raw_range"]])
            elif kind == "range":
                anchor = self.address.get(source[0])
                if anchor not in self.anchors:
                    continue
                now = time.time()
                rx, fp = message["data"].get("rx_power"), message["data"].get("fp_power")
                clear = rx is None or fp is None or rx - fp <= MAX_BLUR_DB
                believed = clear and self._believed(anchor, now, message["data"]["raw_range"])
                self.ranges.append([now, anchor, message["data"]["raw_range"], rx, fp, believed])
                if not clear:
                    self.blurred += 1
                    continue
                if not believed:
                    self.dropped += 1
                    continue
                self.last[anchor] = (now, message["data"]["raw_range"])
                if len(self.last) == 3 and all(now - at < MAX_AGE_S for at, _ in self.last.values()):
                    x, y, z2 = solve(self.anchors, {a: r for a, (at, r) in self.last.items()})
                    self.count += 1
                    turned = (self.cos * x + self.sin * y, self.cos * y - self.sin * x)
                    self.solved.append([now, turned[0], turned[1], z2])
                    self.on_position(turned[0], turned[1], z2)


def watch(seconds):
    positions = Positions(lambda x, y, z2: None)
    positions.start()
    end = time.time() + seconds
    print("each second, for anchors 1 2 3: how far the first path is under the whole signal (dB, 9 at most to fly) "
          "and the range (m)", flush=True)
    while time.time() < end:
        time.sleep(1.0)
        since = time.time() - 1.0
        cells = []
        good = True
        for anchor in sorted(positions.anchors):
            rows = [r for r in positions.ranges if r[1] == anchor and r[0] >= since and r[3] is not None
                    and r[4] is not None]
            if not rows:
                cells.append("   -        ")
                good = False
                continue
            blur = sum(r[3] - r[4] for r in rows) / len(rows)
            reach = sorted(r[2] for r in rows)[len(rows) // 2]
            good = good and blur <= MAX_BLUR_DB
            cells.append(f"{blur:5.1f} {reach:5.2f} ")
        print(" | ".join(cells) + ("  ok" if good else "  POOR"), flush=True)
    positions.running = False


if __name__ == "__main__":
    import sys

    watch(float(sys.argv[1]) if len(sys.argv) > 1 else 120.0)
