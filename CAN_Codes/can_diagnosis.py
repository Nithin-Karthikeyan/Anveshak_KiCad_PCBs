#!/usr/bin/env python3
"""Live CAN bus diagnostics for the drive motor boards. Read-only, no ROS needed.

  ./can_diag.py                              # can1, boards 1-6
  ./can_diag.py --boards 1,2,3,4,5,6 --log diag.csv
  ./can_diag.py --help

Web dashboard: open http://<pi-ip>:8080 in a browser (on by default, --port 0 disables,
--quiet turns off the terminal view so it can run in the background).

Safe to run next to joy_can.py: it only listens and never sends a frame.

  Board status   0x300+ID  [ticks int32 LE, current12|state4 u16 LE, tec, rec]
  Commands       0x200+ID  [pwm, dir] or [0] (stop), as sent by joy_can.py

Shows, per board: link (OK / STALE / NEVER), time since last frame, frame rate,
worst gap, ticks and ticks/s, current, board state, TEC/REC with the CAN error
level they imply, peak TEC/REC, and the last command seen on the bus.
Also shows the Pi's own CAN controller (state, TEC/REC, error statistics),
decoded Linux error frames, frames from unexpected IDs, an event log and hints.

Error frames only appear if the Pi's CAN driver reports bus errors:
  sudo ip link set can1 down
  sudo ip link set can1 type can bitrate 500000 berr-reporting on restart-ms 100
  sudo ip link set can1 up
(use your boards' real bitrate)
"""
import argparse, collections, csv, json, select, socket, struct, subprocess, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

CMD_BASE, STATUS_BASE = 0x200, 0x300
FRAME = "=IB3x8s"                                    # struct can_frame
CAN_EFF_FLAG, CAN_RTR_FLAG, CAN_ERR_FLAG = 0x80000000, 0x40000000, 0x20000000
CAN_ERR_MASK = 0x1FFFFFFF
CAN_RAW_ERR_FILTER = getattr(socket, "CAN_RAW_ERR_FILTER", 2)

# Top 4 bits of the status word, assuming ESP32 TWAI firmware (twai_state_t)
BOARD_STATES = {0: "STOPPED", 1: "RUNNING", 2: "BUS_OFF", 3: "RECOVERING"}

# Linux error frame decoding (linux/can/error.h)
ERR_CLASSES = [(0x001, "tx_timeout"), (0x002, "arb_lost"), (0x004, "controller"),
               (0x008, "protocol"), (0x010, "transceiver"), (0x020, "no_ack"),
               (0x040, "bus_off"), (0x080, "bus_error"), (0x100, "restarted")]
CTRL_BITS = [(0x01, "rx_overflow"), (0x02, "tx_overflow"), (0x04, "rx_warning"),
             (0x08, "tx_warning"), (0x10, "rx_passive"), (0x20, "tx_passive"),
             (0x40, "back_to_active")]
PROT_BITS = [(0x01, "bit"), (0x02, "form"), (0x04, "stuff"), (0x08, "bit0"),
             (0x10, "bit1"), (0x20, "overload")]
CRC_LOCATIONS = (0x08, 0x18)                         # CRC sequence, CRC delimiter

USE_COLOR = sys.stdout.isatty()
COLORS = {"g": "32", "y": "33", "r": "31", "dim": "2", "b": "1"}


def paint(text, c):
    return f"\033[{COLORS[c]}m{text}\033[0m" if USE_COLOR and c else text


def cell(text, width, c=None, left=False):
    text = str(text)
    return paint(text.ljust(width) if left else text.rjust(width), c)


def s32(x):
    return ((x + 2**31) % 2**32) - 2**31


def state_name(st):
    return "-" if st is None else BOARD_STATES.get(st, f"code {st}")


def err_level(tec, rec):
    if tec is None:
        return "-"
    m = max(tec, rec)
    return "PASSIVE" if m >= 128 else "WARNING" if m >= 96 else "ACTIVE"


LEVEL_COLOR = {"ACTIVE": "g", "WARNING": "y", "PASSIVE": "r", "-": "dim"}


def pi_controller(iface):
    """State and statistics of the Pi's own CAN controller, from `ip -json`."""
    try:
        out = subprocess.run(["ip", "-details", "-statistics", "-json", "link", "show", iface],
                             capture_output=True, text=True, timeout=1)
        link = json.loads(out.stdout)[0]
    except Exception as e:
        return {"error": (out.stderr.strip() if "out" in locals() and out.stderr else str(e))}
    info = link.get("linkinfo", {})
    d, x = info.get("info_data", {}), info.get("info_xstats", {})
    s = link.get("stats64") or link.get("stats") or {}
    rx, tx = s.get("rx", {}), s.get("tx", {})
    return {
        "up": "UP" in link.get("flags", []),
        "state": d.get("state"),
        "bitrate": d.get("bittiming", {}).get("bitrate"),
        "restart_ms": d.get("restart_ms"),
        "tec": d.get("berr_counter", {}).get("tx"),
        "rec": d.get("berr_counter", {}).get("rx"),
        "bus_error": x.get("bus_error"), "arb_lost": x.get("arbitration_lost"),
        "err_warn": x.get("error_warning"), "err_pass": x.get("error_passive"),
        "bus_off": x.get("bus_off"), "restarts": x.get("restarts"),
        "rx_err": rx.get("errors"), "rx_drop": rx.get("dropped"), "rx_over": rx.get("over_errors"),
        "tx_err": tx.get("errors"), "tx_drop": tx.get("dropped"),
    }


class Board:
    def __init__(self, bid):
        self.id = bid
        self.frames = self.short = self.cmds = 0
        self.last = self.cmd = self.cmd_t = None
        self.max_gap = 0.0
        self.ticks = self.current = self.state = self.tec = self.rec = None
        self.peak_tec = self.peak_rec = 0
        self.rx_times = collections.deque()
        self.tick_hist = collections.deque()
        self.stale = False
        self.hist = collections.deque(maxlen=120)    # 1 Hz: (ticks/s, amps, tec, rec)

    def rate(self, now):
        while self.rx_times and now - self.rx_times[0] > 1.0:
            self.rx_times.popleft()
        return len(self.rx_times)

    def ticks_per_s(self, now):
        while len(self.tick_hist) > 2 and now - self.tick_hist[0][0] > 1.0:
            self.tick_hist.popleft()
        if len(self.tick_hist) < 2:
            return 0.0
        (t0, k0), (t1, k1) = self.tick_hist[0], self.tick_hist[-1]
        return s32(k1 - k0) / (t1 - t0) if t1 > t0 else 0.0


class Diag:
    def __init__(self, iface, board_ids, stale_s=0.5, jump=5000, log_path=None):
        self.iface = iface
        self.boards = {b: Board(b) for b in board_ids}
        self.stale_s, self.jump = stale_s, jump
        self.t0 = time.monotonic()
        self.bus_times, self.err_times = collections.deque(), collections.deque()
        self.unknown = collections.Counter()
        self.errs = collections.Counter()
        self.events = collections.deque(maxlen=60)
        self.pi = {}
        self.url = None
        self.last_sock_err = None
        self.log = self.log_f = None
        if log_path:
            self.log_f = open(log_path, "a", newline="")
            self.log = csv.writer(self.log_f)
            if self.log_f.tell() == 0:
                self.log.writerow(["unix_time", "kind", "board", "ticks", "current_A", "state",
                                   "tec", "rec", "rate_hz", "age_ms", "detail"])

    # ---------- logging ----------
    def event(self, msg, board=""):
        self.events.append(f"{time.strftime('%H:%M:%S')}  {msg}")
        if self.log:
            self.log.writerow([f"{time.time():.3f}", "event", board, "", "", "", "", "", "", "", msg])
            self.log_f.flush()

    # ---------- receiving ----------
    def drain(self, sock, now):
        while True:
            try:
                raw = sock.recv(16)
            except BlockingIOError:
                return
            except OSError as e:
                if str(e) != self.last_sock_err:
                    self.last_sock_err = str(e)
                    self.event(f"socket error: {e}")
                time.sleep(0.2)
                return
            self.last_sock_err = None
            self.handle(raw, now)

    def handle(self, raw, now):
        can_id, dlc, data = struct.unpack(FRAME, raw)
        if can_id & CAN_ERR_FLAG:
            self.err_times.append(now)
            self.on_error(can_id & CAN_ERR_MASK, data)
            return
        self.bus_times.append(now)
        if can_id & CAN_EFF_FLAG:
            self.unknown[f"ext 0x{can_id & CAN_ERR_MASK:08X}"] += 1
            return
        if can_id & CAN_RTR_FLAG:
            self.unknown[f"rtr 0x{can_id & 0x7FF:03X}"] += 1
            return
        cid = can_id & 0x7FF
        if cid - STATUS_BASE in self.boards and cid >= STATUS_BASE:
            self.on_status(self.boards[cid - STATUS_BASE], dlc, data, now)
        elif cid - CMD_BASE in self.boards and CMD_BASE <= cid < STATUS_BASE:
            self.on_cmd(self.boards[cid - CMD_BASE], dlc, data, now)
        else:
            self.unknown[f"0x{cid:03X}"] += 1

    def on_status(self, b, dlc, data, now):
        if dlc < 8:
            b.short += 1
            return
        ticks, cs, tec, rec = struct.unpack("<iHBB", data)
        cur, st = cs & 0x0FFF, cs >> 12
        if b.last is None:
            self.event(f"board {b.id}: first frame (state {state_name(st)}, TEC {tec}, REC {rec})", b.id)
        else:
            gap = now - b.last
            b.max_gap = max(b.max_gap, gap)
            if b.stale:
                self.event(f"board {b.id}: back after {gap:.2f}s of silence", b.id)
            if st != b.state:
                self.event(f"board {b.id}: state {state_name(b.state)} -> {state_name(st)}", b.id)
            old, new = err_level(b.tec, b.rec), err_level(tec, rec)
            if old != new:
                self.event(f"board {b.id}: {old} -> {new} (TEC {tec}, REC {rec})", b.id)
            if abs(s32(ticks - b.ticks)) > self.jump:
                self.event(f"board {b.id}: ticks jumped {b.ticks} -> {ticks} "
                           f"(board reset? two boards with the same ID?)", b.id)
        b.stale = False
        b.frames += 1
        b.last = now
        b.rx_times.append(now)
        b.tick_hist.append((now, ticks))
        b.ticks, b.current, b.state, b.tec, b.rec = ticks, cur, st, tec, rec
        b.peak_tec, b.peak_rec = max(b.peak_tec, tec), max(b.peak_rec, rec)

    def on_cmd(self, b, dlc, data, now):
        if dlc >= 2:
            b.cmd = data[0] if data[1] else -data[0]
        elif dlc == 1:
            b.cmd = "stop" if data[0] == 0 else f"pwm {data[0]}"
        else:
            b.cmd = "empty"
        b.cmd_t = now
        b.cmds += 1

    def on_error(self, cls, data):
        for bit, name in ERR_CLASSES:
            if cls & bit:
                self.errs[name] += 1
        if cls & 0x004:
            for bit, name in CTRL_BITS:
                if data[1] & bit:
                    self.errs["ctrl:" + name] += 1
        if cls & 0x008:
            for bit, name in PROT_BITS:
                if data[2] & bit:
                    self.errs["prot:" + name] += 1
            if data[3] in CRC_LOCATIONS:
                self.errs["prot:crc"] += 1

    # ---------- Pi controller ----------
    def poll_pi(self, p):
        prev = self.pi
        if prev and "error" not in p and "error" not in prev:
            if p.get("state") != prev.get("state"):
                self.event(f"Pi controller {prev.get('state')} -> {p.get('state')}")
            for key, what in (("bus_off", "went BUS-OFF"), ("restarts", "restarted"),
                              ("err_pass", "went ERROR-PASSIVE")):
                a, b = prev.get(key), p.get(key)
                if a is not None and b is not None and b > a:
                    self.event(f"Pi controller {what} ({b - a}x)")
            if prev.get("up") and not p.get("up"):
                self.event(f"{self.iface} went DOWN")
        self.pi = p

    # ---------- analysis ----------
    def check_stale(self, now):
        for b in self.boards.values():
            if b.last is not None and not b.stale and now - b.last > self.stale_s:
                b.stale = True
                self.event(f"board {b.id}: silent for > {self.stale_s}s "
                           f"(last TEC {b.tec}, REC {b.rec}, state {state_name(b.state)})", b.id)

    def hints(self, now):
        h, p = [], self.pi
        if "error" in p:
            h.append(f"can't read {self.iface}: {p['error']}")
        elif p:
            if not p.get("up"):
                h.append(f"{self.iface} is DOWN: sudo ip link set {self.iface} up type can bitrate <rate>")
            st = p.get("state")
            if st and st != "ERROR-ACTIVE" and p.get("up"):
                h.append(f"Pi controller is {st}: errors on the bus (see error frames / wiring)")
            if p.get("restart_ms") == 0:
                h.append("restart-ms is 0: if the Pi goes BUS-OFF it stays off until can1 is restarted")
        never = [b.id for b in self.boards.values() if b.last is None]
        if never and now - self.t0 > 1.0:
            h.append(f"never heard from board(s) {never}: power, DIP ID (power-cycle after changing), "
                     f"CAN-H/L wiring, bitrate")
        strays = sorted(k for k in self.unknown if k.startswith("0x3"))
        if strays:
            h.append(f"status-range frames from unexpected IDs {strays}: a DIP ID doesn't match --boards")
        for b in self.boards.values():
            if b.tec is None:
                continue
            if max(b.tec, b.rec) >= 96:
                h.append(f"board {b.id} error counters high (TEC {b.tec}, REC {b.rec}): "
                         f"noise / loose wire / termination near it")
            elif max(b.peak_tec, b.peak_rec) >= 96:
                h.append(f"board {b.id} counters peaked at TEC {b.peak_tec} / REC {b.peak_rec} earlier")
            if b.state not in (None, 1):
                h.append(f"board {b.id} reports state {state_name(b.state)}")
            if b.short:
                h.append(f"board {b.id} sent {b.short} frames shorter than 8 bytes: firmware/format mismatch")
            if b.cmd_t is not None and b.rate(now) and b.ticks_per_s(now) == 0 \
                    and isinstance(b.cmd, int) and abs(b.cmd) > 40 and now - b.cmd_t < 1.0:
                h.append(f"board {b.id} commanded {b.cmd} but ticks not moving: motor/driver/encoder?")
        if self.errs["no_ack"]:
            h.append("Pi sent frames nobody ACKed: boards off, wrong bitrate, or bus open between Pi and boards")
        prot = sum(v for k, v in self.errs.items() if k.startswith("prot:"))
        if prot:
            h.append(f"{prot} protocol errors (bit/stuff/form/CRC): noise, termination "
                     f"(CAN-H to CAN-L should read ~60 ohm powered off), loose wire, bitrate mismatch")
        if self.errs["ctrl:rx_overflow"] or (p.get("rx_over") or 0):
            h.append("Pi RX overflow: frames arriving faster than they are read")
        return h

    # ---------- output ----------
    def housekeep(self, now):
        self.check_stale(now)
        for dq in (self.bus_times, self.err_times):
            while dq and now - dq[0] > 1.0:
                dq.popleft()

    def draw(self, now):
        L = [paint(f"CAN diag  {self.iface}", "b") +
             f"   up {now - self.t0:.0f}s   bus frames/s {len(self.bus_times)}"
             f"   error frames/s {len(self.err_times)}   (Ctrl+C to quit)"]
        L.append(f"web: {self.url}" if self.url else "web: off")
        L.append("")

        p = self.pi
        if "error" in p:
            L.append(paint(f"Pi controller: {p['error']}", "r"))
        elif p:
            st = p.get("state") or ("DOWN" if not p.get("up") else "?")
            c = "g" if st == "ERROR-ACTIVE" else "y" if st in ("ERROR-WARNING", "ERROR-PASSIVE") else "r"
            L.append(f"Pi controller  {paint(st, c)}   bitrate {p.get('bitrate')}   "
                     f"TEC {p.get('tec', '-')}  REC {p.get('rec', '-')}   restart-ms {p.get('restart_ms')}")
            L.append(paint(f"  since up: bus errors {p.get('bus_error')}  arb lost {p.get('arb_lost')}  "
                           f"warning {p.get('err_warn')}  passive {p.get('err_pass')}  "
                           f"bus-off {p.get('bus_off')}  restarts {p.get('restarts')}  |  "
                           f"rx err {p.get('rx_err')} drop {p.get('rx_drop')} overrun {p.get('rx_over')}  |  "
                           f"tx err {p.get('tx_err')} drop {p.get('tx_drop')}", "dim"))
        L.append("")

        L.append(paint(" ID  link     age_ms   Hz  maxgap_ms        ticks    ticks/s   amps  "
                       "state        TEC  REC  level    peak T/R     cmd  cmd_age", "b"))
        for b in self.boards.values():
            if b.last is None:
                L.append(f"{b.id:>3}  " + cell("NEVER", 6, "r", True) +
                         paint("   no status frame received yet", "dim"))
                continue
            age = now - b.last
            stale = age > self.stale_s
            lvl = err_level(b.tec, b.rec)
            cmd = "-" if b.cmd is None else b.cmd
            cmd_age = "-" if b.cmd_t is None else f"{now - b.cmd_t:.1f}s"
            L.append(" ".join([
                f"{b.id:>3} ",
                cell("STALE" if stale else "OK", 6, "r" if stale else "g", True),
                cell(f"{age * 1000:.0f}", 8, "r" if stale else None),
                cell(b.rate(now), 4),
                cell(f"{b.max_gap * 1000:.0f}", 10),
                cell(b.ticks, 12),
                cell("-" if stale else f"{b.ticks_per_s(now):.0f}", 10),
                cell(f"{b.current * 0.01:.2f}", 6),
                " " + cell(state_name(b.state), 11, "g" if b.state == 1 else "r", True),
                cell(b.tec, 4, LEVEL_COLOR[err_level(b.tec, 0)]),
                cell(b.rec, 4, LEVEL_COLOR[err_level(0, b.rec)]),
                " " + cell(lvl, 8, LEVEL_COLOR[lvl], True),
                cell(f"{b.peak_tec}/{b.peak_rec}", 8),
                cell(cmd, 8),
                cell(cmd_age, 8),
            ]))
        L.append("")

        if self.errs:
            top = ", ".join(f"{k} {v}" for k, v in self.errs.most_common(10))
            L.append(paint("Error frames seen by the Pi: ", "y") + top)
        else:
            L.append(paint("Error frames seen by the Pi: none", "dim") +
                     paint("  (needs berr-reporting on to see bus errors)", "dim"))
        if self.unknown:
            L.append(paint("Unexpected IDs: ", "y") +
                     ", ".join(f"{k} x{v}" for k, v in self.unknown.most_common(8)))
        L.append("")

        L.append(paint("Hints", "b"))
        hints = self.hints(now)
        L += [paint("  ! " + x, "y") for x in hints] or [paint("  nothing wrong detected", "g")]
        L.append("")
        L.append(paint("Events", "b"))
        L += ["  " + e for e in list(self.events)[-12:]] or [paint("  none yet", "dim")]

        sys.stdout.write(("\033[H\033[2J" if USE_COLOR else "\n" + "=" * 100 + "\n") + "\n".join(L) + "\n")
        sys.stdout.flush()

    def sample(self, now):
        for b in self.boards.values():
            if b.last is None or now - b.last > self.stale_s:
                b.hist.append((None, None, b.tec, b.rec))
            else:
                b.hist.append((round(b.ticks_per_s(now)), round(b.current * 0.01, 2), b.tec, b.rec))

    def to_dict(self, now):
        boards = []
        for b in self.boards.values():
            d = {"id": b.id, "history": list(b.hist)}
            if b.last is None:
                d["link"] = "NEVER"
            else:
                age = now - b.last
                stale = age > self.stale_s
                d.update(link="STALE" if stale else "OK", age_ms=round(age * 1000), hz=b.rate(now),
                         max_gap_ms=round(b.max_gap * 1000), frames=b.frames, ticks=b.ticks,
                         ticks_s=None if stale else round(b.ticks_per_s(now)),
                         amps=round(b.current * 0.01, 2), state=state_name(b.state), state_code=b.state,
                         tec=b.tec, rec=b.rec, level=err_level(b.tec, b.rec),
                         peak_tec=b.peak_tec, peak_rec=b.peak_rec, short=b.short)
            d.update(cmd=b.cmd, cmd_age_s=None if b.cmd_t is None else round(now - b.cmd_t, 1),
                     cmds=b.cmds)
            boards.append(d)
        return {"iface": self.iface, "uptime_s": round(now - self.t0), "stale_s": self.stale_s,
                "bus_fps": len(self.bus_times), "err_fps": len(self.err_times), "pi": self.pi,
                "boards": boards, "errors": dict(self.errs.most_common()),
                "unknown": dict(self.unknown.most_common(20)), "hints": self.hints(now),
                "events": list(self.events)[::-1]}

    def reset(self):
        for b in self.boards.values():
            b.peak_tec, b.peak_rec = b.tec or 0, b.rec or 0
            b.max_gap, b.short = 0.0, 0
        self.errs.clear()
        self.unknown.clear()
        self.events.clear()
        self.event("peaks, error counts, unexpected IDs and events reset")

    def snapshot(self, now):
        if not self.log:
            return
        for b in self.boards.values():
            if b.last is None:
                self.log.writerow([f"{time.time():.3f}", "board", b.id, "", "", "", "", "", 0, "", "never"])
                continue
            self.log.writerow([f"{time.time():.3f}", "board", b.id, b.ticks, f"{b.current * 0.01:.2f}",
                               state_name(b.state), b.tec, b.rec, b.rate(now),
                               f"{(now - b.last) * 1000:.0f}", "stale" if b.stale else "ok"])
        self.log_f.flush()


def open_socket(iface):
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_ERR_FILTER, struct.pack("=I", CAN_ERR_MASK))
    sock.bind((iface,))
    sock.setblocking(False)
    return sock


def local_ips():
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=1).stdout
        return [ip for ip in out.split() if ":" not in ip] or ["<pi-ip>"]
    except Exception:
        return ["<pi-ip>"]


def start_web(diag, lock, port):
    page = PAGE.encode()

    class Handler(BaseHTTPRequestHandler):
        def reply(self, code, ctype, body):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/api/status":
                with lock:
                    body = json.dumps(diag.to_dict(time.monotonic())).encode()
                self.reply(200, "application/json", body)
            elif path in ("/", "/index.html"):
                self.reply(200, "text/html; charset=utf-8", page)
            else:
                self.reply(404, "text/plain", b"not found")

        def do_POST(self):
            if self.path == "/api/reset":
                with lock:
                    diag.reset()
                self.reply(200, "application/json", b'{"ok":true}')
            else:
                self.reply(404, "text/plain", b"not found")

        def log_message(self, *args):
            pass

    srv = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def main():
    global USE_COLOR
    ap = argparse.ArgumentParser(description="Read-only CAN diagnostics for the drive motor boards")
    ap.add_argument("--iface", default="can1")
    ap.add_argument("--boards", default="1,2,3,4,5,6", help="comma-separated DIP IDs (default 1-6)")
    ap.add_argument("--stale", type=float, default=0.5, help="seconds of silence before a board is STALE")
    ap.add_argument("--jump", type=int, default=5000, help="ticks change per frame that counts as a jump")
    ap.add_argument("--refresh", type=float, default=0.5, help="terminal refresh period, seconds")
    ap.add_argument("--port", type=int, default=8080, help="web dashboard port, 0 = off (default 8080)")
    ap.add_argument("--quiet", action="store_true", help="no terminal view (web only)")
    ap.add_argument("--log", help="append events + 1 Hz per-board snapshots to this CSV file")
    ap.add_argument("--no-color", action="store_true")
    a = ap.parse_args()
    if a.no_color:
        USE_COLOR = False

    try:
        sock = open_socket(a.iface)
    except OSError as e:
        sys.exit(f"can't open {a.iface}: {e}\n"
                 f"check it exists and is up:  ip link show {a.iface}")

    d = Diag(a.iface, [int(x) for x in a.boards.split(",") if x.strip()],
             a.stale, a.jump, a.log)
    lock = threading.Lock()
    if a.port:
        try:
            start_web(d, lock, a.port)
            d.url = "  ".join(f"http://{ip}:{a.port}" for ip in local_ips())
        except OSError as e:
            d.event(f"web server failed on port {a.port}: {e}")
    if a.quiet:
        print(f"can_diag on {a.iface}, web: {d.url or 'off'}  (Ctrl+C to quit)", flush=True)

    next_draw = next_pi = next_sample = 0.0
    try:
        while True:
            readable, _, _ = select.select([sock], [], [], 0.05)
            now = time.monotonic()
            pi = None
            if now >= next_pi:
                pi = pi_controller(a.iface)          # subprocess: run outside the lock
                next_pi = now + 1.0
            with lock:
                if readable:
                    d.drain(sock, now)
                if pi is not None:
                    d.poll_pi(pi)
                d.housekeep(now)
                if now >= next_sample:
                    d.sample(now)
                    d.snapshot(now)
                    next_sample = now + 1.0
                if not a.quiet and now >= next_draw:
                    d.draw(now)
                    next_draw = now + a.refresh
    except KeyboardInterrupt:
        print()
    finally:
        if d.log_f:
            d.log_f.close()


PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>CAN diag</title>
<style>
  :root { --bg:#0f1419; --panel:#171e26; --line:#26313d; --text:#d6dde5; --dim:#7d8894;
          --ok:#3fb950; --warn:#e3a13b; --bad:#f2554b; --accent:#58a6ff; --rec:#c78cff; }
  * { box-sizing:border-box; }
  body { margin:0; background:var(--bg); color:var(--text);
         font:14px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif; }
  .num, td, .mono { font-variant-numeric:tabular-nums; }
  .mono { font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace; font-size:13px; }
  header { display:flex; flex-wrap:wrap; align-items:center; gap:18px; padding:12px 20px;
           border-bottom:1px solid var(--line); position:sticky; top:0; background:var(--bg); z-index:2; }
  header h1 { font-size:17px; margin:0; font-weight:600; }
  .stat { color:var(--dim); } .stat b { color:var(--text); font-weight:600; }
  .dot { width:9px; height:9px; border-radius:50%; display:inline-block; margin-right:6px; background:var(--dim); }
  .dot.live { background:var(--ok); } .dot.dead { background:var(--bad); }
  header .spacer { flex:1; }
  button { background:var(--panel); color:var(--text); border:1px solid var(--line); border-radius:6px;
           padding:6px 12px; font:inherit; cursor:pointer; }
  button:hover { border-color:var(--accent); }
  main { padding:16px 20px 40px; display:grid; gap:16px; max-width:1500px; margin:0 auto; }
  .panel { background:var(--panel); border:1px solid var(--line); border-radius:10px; padding:14px 16px; }
  .panel h2 { font-size:13px; text-transform:uppercase; letter-spacing:.06em; color:var(--dim);
              margin:0 0 10px; font-weight:600; }
  .row2 { display:grid; grid-template-columns:repeat(auto-fit,minmax(380px,1fr)); gap:16px; }
  table { width:100%; border-collapse:collapse; }
  th { text-align:right; color:var(--dim); font-weight:500; font-size:12px; padding:4px 8px;
       border-bottom:1px solid var(--line); white-space:nowrap; }
  td { text-align:right; padding:6px 8px; border-bottom:1px solid var(--line); white-space:nowrap; }
  th.l, td.l { text-align:left; }
  tr:last-child td { border-bottom:none; }
  .scroll { overflow-x:auto; }
  .pill { display:inline-block; padding:1px 8px; border-radius:999px; font-size:12px; font-weight:600; }
  .ok { color:var(--ok); } .warn { color:var(--warn); } .bad { color:var(--bad); } .dim { color:var(--dim); }
  .pill.ok { background:rgba(63,185,80,.15); } .pill.warn { background:rgba(227,161,59,.15); }
  .pill.bad { background:rgba(242,85,75,.15); } .pill.dim { background:rgba(125,136,148,.15); }
  .kv { display:grid; grid-template-columns:repeat(auto-fill,minmax(150px,1fr)); gap:8px 16px; }
  .kv div span { display:block; color:var(--dim); font-size:12px; }
  .kv div span.pill { display:inline-block; margin-top:2px; }
  .kv div b { font-weight:600; font-size:15px; }
  ul { margin:0; padding-left:18px; } li { margin:3px 0; }
  .hints li { color:var(--warn); }
  .events { max-height:300px; overflow-y:auto; }
  .chips span { display:inline-block; border:1px solid var(--line); border-radius:6px; padding:2px 8px; margin:2px 4px 2px 0; }
  .spark { display:block; }
  .chartcell { text-align:left; }
  .chartcell .lbl { font-size:11px; color:var(--dim); }
  details summary { cursor:pointer; color:var(--accent); }
  details p, details li { color:var(--text); }
  details code { background:#0b1016; padding:1px 5px; border-radius:4px; }
  .banner { display:none; background:rgba(242,85,75,.15); color:var(--bad); padding:8px 20px; }
</style>
</head>
<body>
<header>
  <h1><span id="dot" class="dot"></span>CAN diag <span id="iface" class="dim"></span></h1>
  <span class="stat">up <b id="up">-</b></span>
  <span class="stat">bus frames/s <b id="fps">-</b></span>
  <span class="stat">error frames/s <b id="efps">-</b></span>
  <span class="spacer"></span>
  <button id="reset" title="Reset peaks, worst gaps, error-frame counts, unexpected IDs and events">Reset counters</button>
</header>
<div id="banner" class="banner">Lost connection to can_diag on the Pi. Retrying…</div>
<main>
  <section class="panel">
    <h2>Boards</h2>
    <div class="scroll"><table id="boards"></table></div>
  </section>

  <section class="panel">
    <h2>Last 2 minutes</h2>
    <div class="scroll"><table id="charts"></table></div>
  </section>

  <div class="row2">
    <section class="panel">
      <h2>Hints</h2>
      <ul id="hints" class="hints"></ul>
    </section>
    <section class="panel">
      <h2>Pi CAN controller</h2>
      <div id="pi" class="kv"></div>
    </section>
  </div>

  <div class="row2">
    <section class="panel">
      <h2>Error frames seen by the Pi</h2>
      <div id="errors" class="chips"></div>
      <h2 style="margin-top:14px">Unexpected CAN IDs</h2>
      <div id="unknown" class="chips"></div>
    </section>
    <section class="panel">
      <h2>Events (newest first)</h2>
      <div id="events" class="events mono"></div>
    </section>
  </div>

  <section class="panel">
    <details>
      <summary>How to read this</summary>
      <ul>
        <li><b>link</b>: <span class="ok">OK</span> = status frames arriving; <span class="bad">STALE</span> = silent longer than the stale limit (power, wiring, crashed, or bus-off); <span class="bad">NEVER</span> = no frame since can_diag started (power, DIP ID, wiring, bitrate).</li>
        <li><b>age</b>: time since the board's last frame. <b>Hz</b>: frames per second from it. <b>worst gap</b>: longest silence seen. A steady Hz with a small worst gap means a solid link.</li>
        <li><b>ticks</b>: running encoder count, signed, goes down in reverse. <b>ticks/s</b>: wheel speed. <b>A</b>: motor current.</li>
        <li><b>state</b>: what the board says (ESP32 TWAI): RUNNING is normal. RUNNING covers both error-active and error-passive, so check the level.</li>
        <li><b>TEC / REC</b>: the board's transmit / receive error counters. <b>level</b> from them: <span class="ok">ACTIVE</span> &lt; 96, <span class="warn">WARNING</span> ≥ 96, <span class="bad">PASSIVE</span> ≥ 128. Above 255 TEC means bus-off (the board goes silent). <b>peak</b> = highest seen; a non-zero peak with current 0 means a past problem that recovered.</li>
        <li><b>cmd</b>: last command joy_can.py put on the bus for that board (signed PWM, or <i>stop</i> from the watchdog). If cmd is non-zero but ticks/s stays 0, look at the motor, driver or encoder.</li>
        <li><b>Pi CAN controller</b>: the Pi's own state and counters (since can1 came up). Bus errors / passive / bus-off rising means trouble on the wire.</li>
        <li><b>Error frames</b>: <code>no_ack</code> = nobody acknowledged (boards off, wrong bitrate, bus open). <code>prot:bit / stuff / form / crc</code> = corrupted frames (noise, termination ≈ 60 Ω, loose wire, ground). Needs <code>berr-reporting on</code>.</li>
        <li><b>Unexpected IDs</b>: frames from IDs not in the board list. A <code>0x3xx</code> here means a board's DIP ID doesn't match.</li>
      </ul>
    </details>
  </section>
</main>

<script>
const $ = id => document.getElementById(id);
const esc = s => String(s).replace(/[&<>"]/g, c => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));
const fmt = (v, d = "-") => (v === null || v === undefined) ? d : v;
const LEVEL = {ACTIVE:"ok", WARNING:"warn", PASSIVE:"bad"};
const lvl = n => n == null ? "dim" : n >= 128 ? "bad" : n >= 96 ? "warn" : "ok";
const pill = (text, cls) => `<span class="pill ${cls}">${esc(text)}</span>`;

function dur(s) {
  if (s < 60) return s + "s";
  if (s < 3600) return Math.floor(s / 60) + "m " + (s % 60) + "s";
  return Math.floor(s / 3600) + "h " + Math.floor(s % 3600 / 60) + "m";
}

function spark(series, w = 220, h = 38, fixLo = null, fixHi = null) {
  const all = series.flatMap(s => s.v.filter(x => x != null));
  if (!all.length) return `<svg class="spark" width="${w}" height="${h}"><text x="4" y="${h/2+4}" fill="#7d8894" font-size="11">no data</text></svg>`;
  let lo = fixLo ?? Math.min(0, ...all), hi = fixHi ?? Math.max(0, ...all);
  if (fixHi != null) hi = Math.max(hi, ...all);
  if (hi === lo) hi = lo + 1;
  const n = Math.max(...series.map(s => s.v.length));
  const X = i => n <= 1 ? w - 2 : 1 + i * (w - 2) / (n - 1);
  const Y = v => h - 2 - (v - lo) / (hi - lo) * (h - 4);
  let out = "";
  if (lo < 0 && hi > 0) out += `<line x1="0" x2="${w}" y1="${Y(0)}" y2="${Y(0)}" stroke="#26313d"/>`;
  for (const s of series) {
    let d = "", pen = false;
    s.v.forEach((v, i) => {
      if (v == null) { pen = false; return; }
      d += (pen ? "L" : "M") + X(i).toFixed(1) + " " + Y(v).toFixed(1) + " ";
      pen = true;
    });
    if (d) out += `<path d="${d}" fill="none" stroke="${s.c}" stroke-width="1.6"/>`;
  }
  return `<svg class="spark" width="${w}" height="${h}">${out}</svg>`;
}

function renderBoards(data) {
  let h = `<tr><th class="l">ID</th><th class="l">link</th><th>age ms</th><th>Hz</th><th>worst gap ms</th>
           <th>ticks</th><th>ticks/s</th><th>A</th><th class="l">state</th><th>TEC</th><th>REC</th>
           <th class="l">level</th><th>peak TEC/REC</th><th>cmd</th><th>cmd age</th></tr>`;
  for (const b of data.boards) {
    const cmd = b.cmd == null ? "-" : b.cmd;
    const cmdAge = b.cmd_age_s == null ? "-" : b.cmd_age_s + "s";
    if (b.link === "NEVER") {
      h += `<tr><td class="l"><b>${b.id}</b></td><td class="l">${pill("NEVER","bad")}</td>
            <td colspan="11" class="l dim">no status frame received since can_diag started</td>
            <td>${esc(cmd)}</td><td>${cmdAge}</td></tr>`;
      continue;
    }
    const stale = b.link === "STALE";
    const peakCls = Math.max(b.peak_tec, b.peak_rec) >= 96 ? "warn" : "dim";
    h += `<tr>
      <td class="l"><b>${b.id}</b></td>
      <td class="l">${pill(b.link, stale ? "bad" : "ok")}</td>
      <td class="${stale ? "bad" : ""}">${b.age_ms}</td>
      <td>${b.hz}</td>
      <td>${b.max_gap_ms}</td>
      <td>${b.ticks}</td>
      <td>${fmt(b.ticks_s)}</td>
      <td>${b.amps.toFixed(2)}</td>
      <td class="l">${pill(b.state, b.state_code === 1 ? "ok" : "bad")}</td>
      <td class="${lvl(b.tec)}">${b.tec}</td>
      <td class="${lvl(b.rec)}">${b.rec}</td>
      <td class="l">${pill(b.level, LEVEL[b.level] || "dim")}</td>
      <td class="${peakCls}">${b.peak_tec} / ${b.peak_rec}</td>
      <td>${esc(cmd)}</td>
      <td>${cmdAge}</td></tr>`;
  }
  $("boards").innerHTML = h;
}

function renderCharts(data) {
  let h = `<tr><th class="l">ID</th><th class="l">ticks/s</th><th class="l">current (A)</th>
           <th class="l">TEC <span style="color:var(--bad)">■</span> / REC <span style="color:var(--rec)">■</span> (line at 96 / 128)</th></tr>`;
  for (const b of data.boards) {
    const hs = b.history || [];
    const col = i => hs.map(r => r[i]);
    const last = a => { for (let i = a.length - 1; i >= 0; i--) if (a[i] != null) return a[i]; return "-"; };
    const errSvg = spark([{v: col(2), c: "#f2554b"}, {v: col(3), c: "#c78cff"}], 220, 38, 0, 140)
      .replace("</svg>", (() => {
        const Y = v => 38 - 2 - v / 140 * 34;
        return `<line x1="0" x2="220" y1="${Y(96)}" y2="${Y(96)}" stroke="#e3a13b" stroke-dasharray="3 3" opacity=".5"/>` +
               `<line x1="0" x2="220" y1="${Y(128)}" y2="${Y(128)}" stroke="#f2554b" stroke-dasharray="3 3" opacity=".5"/></svg>`;
      })());
    h += `<tr><td class="l"><b>${b.id}</b></td>
      <td class="chartcell">${spark([{v: col(0), c: "#58a6ff"}])}<span class="lbl">now ${last(col(0))}</span></td>
      <td class="chartcell">${spark([{v: col(1), c: "#3fb950"}])}<span class="lbl">now ${last(col(1))}</span></td>
      <td class="chartcell">${errSvg}<span class="lbl">now ${last(col(2))} / ${last(col(3))}</span></td></tr>`;
  }
  $("charts").innerHTML = h;
}

function renderPi(p) {
  if (!p || p.error) { $("pi").innerHTML = `<div class="bad">${esc(p ? p.error : "no data yet")}</div>`; return; }
  const st = p.state || (p.up ? "?" : "DOWN");
  const cls = st === "ERROR-ACTIVE" ? "ok" : (st === "ERROR-WARNING" || st === "ERROR-PASSIVE") ? "warn" : "bad";
  const item = (k, v, c = "") => `<div><span>${k}</span><b class="${c}">${esc(fmt(v))}</b></div>`;
  const nz = v => v ? "warn" : "";
  $("pi").innerHTML =
    `<div><span>state</span>${pill(st, cls)}</div>` +
    item("bitrate", p.bitrate) + item("TEC", p.tec, lvl(p.tec)) + item("REC", p.rec, lvl(p.rec)) +
    item("restart-ms", p.restart_ms, p.restart_ms === 0 ? "warn" : "") +
    item("bus errors", p.bus_error, nz(p.bus_error)) + item("arbitration lost", p.arb_lost) +
    item("went warning", p.err_warn, nz(p.err_warn)) + item("went passive", p.err_pass, nz(p.err_pass)) +
    item("went bus-off", p.bus_off, p.bus_off ? "bad" : "") + item("restarts", p.restarts, nz(p.restarts)) +
    item("rx errors", p.rx_err, nz(p.rx_err)) + item("rx dropped", p.rx_drop, nz(p.rx_drop)) +
    item("rx overrun", p.rx_over, nz(p.rx_over)) + item("tx errors", p.tx_err, nz(p.tx_err)) +
    item("tx dropped", p.tx_drop, nz(p.tx_drop));
}

function render(data) {
  $("iface").textContent = data.iface;
  $("up").textContent = dur(data.uptime_s);
  $("fps").textContent = data.bus_fps;
  $("efps").textContent = data.err_fps;
  $("efps").className = data.err_fps ? "bad" : "";
  renderBoards(data);
  renderCharts(data);
  renderPi(data.pi);
  $("hints").innerHTML = data.hints.length
    ? data.hints.map(x => `<li>${esc(x)}</li>`).join("")
    : `<li class="ok" style="list-style:none;margin-left:-18px">Nothing wrong detected.</li>`;
  const errs = Object.entries(data.errors);
  $("errors").innerHTML = errs.length
    ? errs.map(([k, v]) => `<span class="${k === "no_ack" || k.startsWith("prot") || k === "bus_off" ? "bad" : "warn"}">${esc(k)} <b>${v}</b></span>`).join("")
    : `<span class="dim" style="border:none;padding:0">none (needs <code>berr-reporting on</code> to see bus errors)</span>`;
  const unk = Object.entries(data.unknown);
  $("unknown").innerHTML = unk.length
    ? unk.map(([k, v]) => `<span class="${k.startsWith("0x3") ? "bad" : ""}">${esc(k)} ×${v}</span>`).join("")
    : `<span class="dim" style="border:none;padding:0">none</span>`;
  $("events").innerHTML = data.events.length
    ? data.events.map(e => `<div>${esc(e)}</div>`).join("")
    : `<div class="dim">none yet</div>`;
}

async function poll() {
  try {
    const r = await fetch("/api/status", {cache: "no-store"});
    if (!r.ok) throw new Error(r.status);
    render(await r.json());
    $("dot").className = "dot live";
    $("banner").style.display = "none";
  } catch (e) {
    $("dot").className = "dot dead";
    $("banner").style.display = "block";
  }
  setTimeout(poll, 500);
}

$("reset").onclick = async () => {
  try { await fetch("/api/reset", {method: "POST"}); } catch (e) {}
};
poll();
</script>
</body>
</html>
"""


if __name__ == "__main__":
    main()
