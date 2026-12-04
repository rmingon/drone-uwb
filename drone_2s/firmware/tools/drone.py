#!/usr/bin/env python3

import argparse
import http.server
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time

PORT = 7053
YAW_SIGNS = (+1, -1, -1, +1)
HTTP_PORT = 7054
PING_PERIOD_S = 0.1
FIRMWARE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IMAGE = os.path.join(FIRMWARE_DIR, ".pio", "build", "esp32dev", "firmware.bin")

DESCRIPTION_OFFSET = 0x20
HASH_AT = 144
HASH_BYTES = 8


class Link:
    def __init__(self, ip=None):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.bind(("", PORT))
        self.sock.settimeout(0.2)
        self.ip = ip
        self.hello = None
        self.listeners = []
        self.running = True
        self.lock = threading.Lock()

    def send(self, message):
        if self.ip:
            self.sock.sendto(json.dumps(message).encode(), (self.ip, PORT))

    def discover(self, timeout_s=8.0):
        end = time.time() + timeout_s
        while time.time() < end:
            message, source = self.receive()
            if not message:
                continue
            if message.get("type") == "hello" and (self.ip is None or source[0] == self.ip):
                self.ip = source[0]
                self.hello = message["data"]
                return True
            print_log(message)
        return False

    def receive(self):
        try:
            data, source = self.sock.recvfrom(4096)
        except socket.timeout:
            return None, None
        try:
            return json.loads(data.decode(errors="replace")), source
        except ValueError:
            return None, None

    def start(self):
        threading.Thread(target=self._ping, daemon=True).start()
        threading.Thread(target=self._listen, daemon=True).start()

    def _ping(self):
        while self.running:
            self.send({"ping": True})
            time.sleep(PING_PERIOD_S)

    def _listen(self):
        while self.running:
            message, source = self.receive()
            if not message or source[0] != self.ip:
                continue
            if message.get("type") == "hello":
                self.hello = message["data"]
            with self.lock:
                listeners = list(self.listeners)
            for listener in listeners:
                listener(message)

    def on(self, listener):
        with self.lock:
            self.listeners.append(listener)

    def stop_motors(self):
        for _ in range(3):
            self.send({"cmd": "stop"})
            time.sleep(0.02)


def print_log(message):
    if message.get("type") == "log":
        print(message["data"]["line"].rstrip("\n"), flush=True)
    elif message.get("type") == "ota":
        data = message["data"]
        extra = f", {data['error']}" if data.get("error") else ""
        print(f"[ota] {data['state']} {data['progress']} %{extra}", flush=True)


def connect(args):
    link = Link(args.ip)
    print("looking for the drone..." if not args.ip else f"waiting for the drone at {args.ip}...", flush=True)
    if not link.discover():
        sys.exit("no hello from the drone: is it powered and on the wifi?")
    h = link.hello
    print(f"drone at {link.ip}: firmware {h['version']} ({h['hash']}, {h['built']}), "
          f"battery {h['battery']:.2f} V, uwb address {h['uwb_address']}, last reset: {h.get('reset', '?')}", flush=True)
    link.start()
    return link


def image_hash(path):
    with open(path, "rb") as f:
        block = f.read(DESCRIPTION_OFFSET + HASH_AT + HASH_BYTES)
    return block[DESCRIPTION_OFFSET + HASH_AT:].hex()


def same_image(reported, wanted):
    return bool(reported) and wanted.startswith(reported)


def pio():
    bundled = os.path.expanduser("~/.platformio/penv/bin/pio")
    return bundled if os.path.exists(bundled) else "pio"


def run_console(link, interactive):
    link.on(print_log)
    try:
        if not interactive:
            while True:
                time.sleep(1)
        print("type a command (m1 30, ma, t 60, to, stop), Ctrl-C to quit", flush=True)
        for line in sys.stdin:
            line = line.strip()
            if line:
                link.send({"cmd": line})
    except KeyboardInterrupt:
        pass
    finally:
        link.stop_motors()


def run_command(link, command, timeout_s):
    done = threading.Event()

    def watch(message):
        print_log(message)
        if message.get("type") == "log" and "bench: ready" in message["data"]["line"]:
            done.set()

    link.on(watch)
    time.sleep(0.3)
    link.send({"cmd": command})
    try:
        if not done.wait(timeout_s):
            link.stop_motors()
            sys.exit(f"no \"bench: ready\" after {timeout_s} s, sent stop")
    except KeyboardInterrupt:
        link.stop_motors()
        sys.exit("interrupted, sent stop")
    time.sleep(0.2)


def run_ota(link, build):
    if build:
        print("building the flight firmware", flush=True)
        if subprocess.call([pio(), "run", "-d", FIRMWARE_DIR, "-e", "esp32dev"], stdout=subprocess.DEVNULL) != 0:
            sys.exit("the build failed, nothing was sent")
    if not os.path.exists(IMAGE):
        sys.exit(f"no image at {IMAGE}, build first")
    wanted = image_hash(IMAGE)
    print(f"image {wanted}, {os.path.getsize(IMAGE)} bytes", flush=True)
    if same_image(link.hello["hash"], wanted):
        print("the drone already runs this image")
        return

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path != "/firmware.bin":
                self.send_error(404)
                return
            with open(IMAGE, "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = http.server.ThreadingHTTPServer(("", HTTP_PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    failed = threading.Event()

    def watch(message):
        print_log(message)
        if message.get("type") == "ota" and message["data"]["state"] == "failed":
            failed.set()

    link.on(watch)
    time.sleep(0.3)
    link.send({"ota": {"port": HTTP_PORT, "path": "/firmware.bin"}})
    end = time.time() + 120
    while time.time() < end and not failed.is_set():
        if link.hello and same_image(link.hello["hash"], wanted):
            print(f"done, the drone runs {wanted}")
            server.shutdown()
            return
        time.sleep(0.5)
    server.shutdown()
    sys.exit("update failed" if failed.is_set() else "the drone did not come back with the new image")


def record(link, command, name, timeout_s):
    info = {}
    chunks = {}
    attitude = {}
    done = threading.Event()
    stopped = threading.Event()

    def watch(message):
        kind = message.get("type")
        if kind == "ident_info":
            info.clear()
            info.update(message["data"])
        elif kind == "ident":
            chunks[message["data"]["i"]] = message["data"]["g"]
        elif kind == "ident_attitude":
            attitude[message["data"]["i"]] = message["data"]["a"]
        else:
            print_log(message)
            if kind == "log":
                if f"{name}: STOPPED" in message["data"]["line"] or "refused" in message["data"]["line"]:
                    stopped.set()
                if "bench: ready" in message["data"]["line"]:
                    done.set()

    def received():
        return sum(len(values) // info.get("width", 4) for values in chunks.values())

    def whole():
        rows = sum(len(values) // info.get("attitude_width", 5) for values in attitude.values())
        return bool(info) and received() >= info["samples"] and rows >= info.get("attitude", 0)

    link.on(watch)
    time.sleep(0.3)
    link.send({"cmd": command})
    try:
        if not done.wait(timeout_s):
            link.stop_motors()
            sys.exit(f"no \"bench: ready\" after {timeout_s} s, sent stop")
        time.sleep(0.3)
        if stopped.is_set():
            sys.exit("the run did not complete, nothing to analyse")
        for _ in range(4):
            if whole():
                break
            print(f"{received()} of {info.get('samples', '?')} samples received, asking again", flush=True)
            done.clear()
            link.send({"cmd": "identdump"})
            done.wait(20)
            time.sleep(0.3)
    except KeyboardInterrupt:
        link.stop_motors()
        sys.exit("interrupted, sent stop")
    if not whole():
        sys.exit("the recording did not arrive whole")

    flat = []
    for start in sorted(chunks):
        flat.extend(chunks[start])
    recording = dict(info)
    width = info.get("width", 4)
    recording["samples"] = [flat[i:i + width] for i in range(0, info["samples"] * width, width)]
    flat = []
    for start in sorted(attitude):
        flat.extend(attitude[start])
    width = info.get("attitude_width", 5)
    recording["attitude_samples"] = [flat[i:i + width] for i in range(0, info.get("attitude", 0) * width, width)]
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), f"{name}_last.json")
    with open(path, "w") as f:
        json.dump(recording, f)
    print(f"recording saved to {path}", flush=True)
    return recording


def run_ident(link, base, delta, damp):
    import ident_fit

    recording = record(link, f"ident {base} {delta} {damp}", "ident", 50)
    if recording["delta"] == 0:
        scale = recording["units_per_dps"]
        for axis, name in enumerate("xyz"):
            values = [sample[axis] / scale for sample in recording["samples"]]
            mean = sum(values) / len(values)
            rms = (sum((v - mean) ** 2 for v in values) / len(values)) ** 0.5
            print(f"  gyro {name}: mean {mean:+.2f} deg/s, rms {rms:.2f} deg/s")
        missed = sum(1 for sample in recording["samples"] if sample[3] & 0x40)
        print(f"  {missed} missed IMU reads, {recording['late']} late wake-ups (no motors: nothing to fit)")
        return
    try:
        ident_fit.report(recording)
    except ValueError as error:
        sys.exit(f"cannot analyse: {error}")


def run_spin(link, duty):
    import spin_fit

    recording = record(link, f"spin {duty}", "spin", 60)
    try:
        spin_fit.report(recording)
    except ValueError as error:
        sys.exit(f"cannot analyse: {error}")


def yaw_trim_from_hold():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hold_last.json")
    try:
        with open(path) as f:
            recording = json.load(f)
        if recording.get("kind") != "hold" or not recording["base"]:
            return 0.0
        quiet = [sample for sample in recording["samples"] if not sample[3] & 0x90]
        means = [sum(sample[4 + motor] for sample in quiet) / len(quiet) for motor in range(4)]
        return sum(sign * mean for sign, mean in zip(YAW_SIGNS, means)) / 4.0 / recording["base"]
    except (OSError, ValueError, KeyError, ZeroDivisionError):
        return 0.0


LEAN_ROLL_DEG = -0.9
LEAN_PITCH_DEG = -1.7
FUSE_PER_S = 0.3
TRIM_BLEND = 0.6
TRIM_MAX = 0.25
TRIM_WINDOW = 0.6
TRIM_MIN_SAMPLES = 100


def trim_path():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "trim.json")


def load_trim():
    try:
        with open(trim_path()) as f:
            trim = json.load(f)
        if len(trim) == 4 and all(isinstance(value, (int, float)) for value in trim):
            return trim, "from earlier hops"
    except (OSError, ValueError):
        pass
    yaw = yaw_trim_from_hold()
    return [yaw * sign for sign in YAW_SIGNS], "the yaw balance of the last hold test"


def learn_trim(recording, trim):
    top = [sample for sample in recording["samples"]
           if sample[3] & 0x10 and not sample[3] & 0x80 and sample[3] & 0x0C != 0x0C]
    top = top[int(len(top) * (1.0 - TRIM_WINDOW)):]
    if len(top) < TRIM_MIN_SAMPLES:
        return None
    means = [sum(sample[4 + motor] for sample in top) / len(top) for motor in range(4)]
    overall = sum(means) / 4.0
    if overall <= 0:
        return None
    seen = [mean / overall - 1.0 for mean in means]
    return [max(-TRIM_MAX, min(TRIM_MAX, old + TRIM_BLEND * (new - old))) for old, new in zip(trim, seen)]


def send_gains(link, gain_percent, trim=(0.0, 0.0, 0.0, 0.0)):
    import ident_fit

    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ident_last.json")
    try:
        with open(path) as f:
            identification = json.load(f)
        if identification.get("kind", "ident") != "ident" or identification["delta"] == 0:
            raise ValueError("it is not an identification with the motors running")
        model = ident_fit.fit(identification)
        mix = ident_fit.mixer(model)
        if mix is None:
            raise ValueError("the motors' effects cannot be told apart")
    except (OSError, ValueError) as error:
        sys.exit(f"no usable identification in {path} ({error}): run ident first")
    tuned = ident_fit.tune(model)
    factor = gain_percent / 100.0
    gains = {
        "mix": [[round(value, 6) for value in row] for row in mix],
        "rate_p": [round(tuned["rate_p"] * factor, 3)] * 3,
        "rate_i": [round(tuned["rate_i"] * factor, 3)] * 3,
        "rate_d": [round(tuned["rate_d"] * factor, 4)] * 3,
        "angle_p": [round(tuned["angle_p"], 3)] * 3,
        "d_filter_s": round(tuned["d_filter_s"], 4),
        "base": identification["base"],
        "trim": [round(value, 4) for value in trim],
    }
    print(f"gains from the identification at base {identification['base']}, battery "
          f"{identification['battery']:.2f} V: rate P {gains['rate_p'][0]}, I {gains['rate_i'][0]}, "
          f"D {gains['rate_d'][0]}, angle P {gains['angle_p'][0]} (rate gains at {gain_percent} %)", flush=True)

    answered = threading.Event()
    accepted = threading.Event()

    def watch(message):
        if message.get("type") == "log" and "bench: gains:" in message["data"]["line"]:
            if "gains: set" in message["data"]["line"]:
                accepted.set()
            answered.set()

    link.on(watch)
    for _ in range(3):
        link.send({"gains": gains})
        if answered.wait(1.5):
            break
    if not accepted.is_set():
        sys.exit("the drone did not take the gains")


def run_hold(link, base, kick, yaw, gain_percent):
    import hold_report

    send_gains(link, gain_percent)
    recording = record(link, f"hold {base} {kick} {yaw}", "hold", 50)
    try:
        hold_report.report(recording)
    except ValueError as error:
        sys.exit(f"cannot analyse: {error}")


def run_att(link, fuse, cue):
    import hold_report

    recording = record(link, f"att {round(fuse * 100)} {cue}", "att", 60)
    try:
        hold_report.report_att(recording)
    except ValueError as error:
        sys.exit(f"cannot analyse: {error}")


def run_hop(link, top, hold_ms, lift, gain_percent, reset_trim, keep_trim, lean_roll, lean_pitch, fuse):
    import hold_report

    if reset_trim and os.path.exists(trim_path()):
        os.remove(trim_path())
    trim, origin = load_trim()
    print("motors trimmed by " + " ".join(f"{value * 100:+.1f}" for value in trim) + f" % ({origin})", flush=True)
    send_gains(link, gain_percent, trim)
    recording = record(link, f"hop {top} {hold_ms} {lift} {round(lean_roll * 10)} {round(lean_pitch * 10)} "
                             f"{round(fuse * 100)}", "hop", 50)
    try:
        result = hold_report.report_hop(recording)
    except ValueError as error:
        sys.exit(f"cannot analyse: {error}")
    learned = None if keep_trim or result["cut"] else learn_trim(recording, trim)
    if learned is None:
        print("trim kept as it was" + (" (the hop was cut)" if result["cut"] else ""), flush=True)
    else:
        with open(trim_path(), "w") as f:
            json.dump(learned, f)
        print("trim for the next hop: " + " ".join(f"{value * 100:+.1f}" for value in learned) + " %", flush=True)


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    parser = argparse.ArgumentParser(description="drone wifi link")
    parser.add_argument("action", nargs="?", default="console", choices=["console", "logs", "cmd", "ota", "reboot", "ident", "spin", "hold", "hop", "att"])
    parser.add_argument("command", nargs="?", help="for cmd: the bench command, quoted")
    parser.add_argument("--ip")
    parser.add_argument("--no-build", action="store_true")
    parser.add_argument("--timeout", type=float, default=30.0, help="for cmd, seconds")
    parser.add_argument("--base", type=int, help="for ident and hold: duty of the four motors (default 55 and 45)")
    parser.add_argument("--kick", type=int, default=15, help="for hold: step on one motor, to disturb the loop")
    parser.add_argument("--yaw", type=int, default=20, help="for hold: degrees the yaw target moves by")
    parser.add_argument("--gain", type=int, default=100, help="for hold and hop: the rate gains, percent of the tuned ones")
    parser.add_argument("--top", type=int, default=80, help="for hop: the duty the four motors are taken to")
    parser.add_argument("--hold-ms", type=int, default=1000, help="for hop: how long they stay there")
    parser.add_argument("--reset-trim", action="store_true",
                        help="for hop: forget what earlier hops showed about each motor's share of the duty")
    parser.add_argument("--keep-trim", action="store_true", help="for hop: do not learn from this one")
    parser.add_argument("--lean-roll", type=float, default=LEAN_ROLL_DEG,
                        help="for hop: degrees of roll to fly at, against a drift (positive leans towards "
                             "motors 2 and 4)")
    parser.add_argument("--lean-pitch", type=float, default=LEAN_PITCH_DEG,
                        help="for hop: degrees of pitch to fly at (positive leans towards motors 3 and 4)")
    parser.add_argument("--fuse", type=float,
                        help="for att and hop: how fast the accelerometer pulls the angle, per second (0.3 by "
                             "default; for hop, 0 leaves the angle to the gyro alone and only records the "
                             "accelerometer)")
    parser.add_argument("--cue", type=int, default=0,
                        help="for att: duty motor 1 turns at for 200 ms when the recording starts, as a signal "
                             "(0: no motor at all; 30 at most; the supply is not checked for it)")
    parser.add_argument("--lift", type=int, default=0,
                        help="for hop: the duty from which the loop holds the attitude, just under what lifts "
                             "the drone (0: it only damps, for a run that stays on the floor)")
    parser.add_argument("--delta", type=int, default=15, help="for ident: step on one motor")
    parser.add_argument("--damp", type=int, default=100, help="for ident: the gyro damper, percent of its usual strength")
    parser.add_argument("--duty", type=int, default=50, help="for spin: duty of the motor running")
    args = parser.parse_args()

    if args.action == "cmd" and not args.command:
        parser.error("cmd needs the command, for example: cmd \"t 60\"")

    link = connect(args)
    if args.action == "console":
        run_console(link, interactive=True)
    elif args.action == "logs":
        run_console(link, interactive=False)
    elif args.action == "cmd":
        run_command(link, args.command, args.timeout)
    elif args.action == "ota":
        run_ota(link, build=not args.no_build)
    elif args.action == "ident":
        run_ident(link, 55 if args.base is None else args.base, args.delta, args.damp)
    elif args.action == "spin":
        run_spin(link, args.duty)
    elif args.action == "hold":
        run_hold(link, 45 if args.base is None else args.base, args.kick, args.yaw, args.gain)
    elif args.action == "hop":
        run_hop(link, args.top, args.hold_ms, args.lift, args.gain, args.reset_trim, args.keep_trim,
                args.lean_roll, args.lean_pitch, FUSE_PER_S if args.fuse is None else args.fuse)
    elif args.action == "att":
        run_att(link, FUSE_PER_S if args.fuse is None else args.fuse, args.cue)
    elif args.action == "reboot":
        link.send({"reboot": True})
        time.sleep(0.5)
    link.running = False


if __name__ == "__main__":
    main()
