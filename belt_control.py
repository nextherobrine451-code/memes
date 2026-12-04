# Author: Adam Oubtrou
import json
import os
import re
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import requests
from flask import Blueprint, abort, jsonify, request, send_file

from topology import Topology, path_for

BASE = Path(__file__).resolve().parent
bp = Blueprint("belts", __name__)

LOG = deque(maxlen=100)


def log(msg):
    LOG.append((time.time(), str(msg)))
    print(time.strftime("%H:%M:%S"), "[belts]", msg, flush=True)


def load_json(path, default):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default


def save_json(path, data):
    p = Path(path)
    tmp = p.with_name(p.name + ".tmp")
    tmp.write_text(json.dumps(data, indent=2))
    os.replace(tmp, p)


LANES = ("n", "s", "e", "w")
LANE_NAMES = {"n": "North", "s": "South", "e": "East", "w": "West"}
LANE_GROUP = {"n": "NS", "s": "NS", "e": "EW", "w": "EW"}

DEFAULT_LANE = {"speed": 50, "min_power": 0, "mode": "follow", "rev": False, "brake": True}
DEFAULT_BOARD = {"yellow": 40, "ramp": 0.5}
for _l in LANES:
    for _k, _v in DEFAULT_LANE.items():
        DEFAULT_BOARD[f"{_k}_{_l}"] = _v

RANGES = {"yellow": (0, 100, int, "Yellow speed"), "ramp": (0.0, 10.0, float, "Ramp time")}
for _l in LANES:
    RANGES[f"speed_{_l}"] = (0, 100, int, f"{LANE_NAMES[_l]} belt speed")
    RANGES[f"min_power_{_l}"] = (0, 60, int, f"{LANE_NAMES[_l]} minimum start power")
MODES = ("follow", "run", "hold")
MODE_KEYS = tuple(f"mode_{l}" for l in LANES)
BOOLS = tuple(f"{k}_{l}" for l in LANES for k in ("rev", "brake"))
TEST_SECONDS = 3


def clean(partial):
    out = {}
    for k, v in partial.items():
        if k in RANGES:
            lo, hi, typ, label = RANGES[k]
            if isinstance(v, bool) or v in (None, ""):
                raise ValueError(f"{label}: enter a number from {lo} to {hi}")
            try:
                x = float(v)
            except (TypeError, ValueError):
                raise ValueError(f"{label}: '{v}' is not a number") from None
            if typ is int:
                if x != int(x):
                    raise ValueError(f"{label} must be a whole number")
                x = int(x)
            else:
                x = round(x, 1)
            if not lo <= x <= hi:
                raise ValueError(f"{label} must be between {lo} and {hi}")
            out[k] = x
        elif k in MODE_KEYS:
            if v not in MODES:
                raise ValueError(f"{k}: must be one of {', '.join(MODES)}")
            out[k] = v
        elif k in BOOLS:
            if not isinstance(v, bool):
                raise ValueError(f"{k}: must be true or false")
            out[k] = v
        else:
            raise ValueError(f"unknown setting '{k}'")
    return out


def migrate_legacy(old):
    new = dict(old)
    for axis, lanes in (("ns", "ns"), ("ew", "ew")):
        for l in lanes:
            for src, dst in ((axis, f"speed_{l}"), (f"mode_{axis}", f"mode_{l}"), (f"rev_{axis}", f"rev_{l}")):
                if src in old and dst not in old:
                    new[dst] = old[src]
    for l in LANES:
        if "min_power" in old and f"min_power_{l}" not in old:
            new[f"min_power_{l}"] = old["min_power"]
        if "brake" in old and f"brake_{l}" not in old:
            new[f"brake_{l}"] = old["brake"]
    for k in ("ns", "ew", "mode_ns", "mode_ew", "rev_ns", "rev_ew", "min_power", "brake"):
        new.pop(k, None)
    return new


def to_params(settings):
    return {k: (int(v) if isinstance(v, bool) else v) for k, v in settings.items()}


def board_base(value):
    v = (value or "").strip()
    if not v:
        return ""
    if "://" not in v:
        v = "http://" + v
    v = v.rstrip("/")
    return v[:-4] if v.endswith("/set") else v


DEMO_CYCLE = [("NS_GREEN", 30), ("NS_YELLOW", 4), ("ALL_RED", 2), ("EW_GREEN", 30), ("EW_YELLOW", 4), ("ALL_RED", 2)]


def demo_target(s, phase, lane):
    speed = s[f"speed_{lane}"]
    mode = s[f"mode_{lane}"]
    if mode == "hold":
        return 0
    if mode == "run":
        return speed
    mine = LANE_GROUP[lane]
    if phase == mine + "_GREEN":
        return speed
    if phase == mine + "_YELLOW":
        return round(speed * s["yellow"] / 100)
    return 0


class Belts:
    def __init__(self, demo=False, monitor=False, topo=None):
        self.demo, self.monitor = demo, monitor
        self.topo = topo or Topology(path_for(demo))
        self.path = BASE / ("belt_config_demo.json" if demo else "belt_config.json")
        d = load_json(self.path, {})
        self.cfg = {"esp_a": str(d.get("esp_a", "")), "esp_b": str(d.get("esp_b", "")), "link": bool(d.get("link", False))}
        self.known = {}
        for i in "AB":
            s = dict(DEFAULT_BOARD)
            try:
                s.update(clean(migrate_legacy((d.get("settings") or {}).get(i, {}))))
            except ValueError:
                pass
            self.known[i] = s
        self.live = {"A": None, "B": None}
        self.lock = threading.RLock()
        self.pool = ThreadPoolExecutor(4)
        self.sim = {"estop": False, "t0": time.time(), "test": {"A": (0.0, None), "B": (0.0, None)}}
        threading.Thread(target=self.poll, daemon=True).start()

    def save(self):
        with self.lock:
            save_json(self.path, {"esp_a": self.cfg["esp_a"], "esp_b": self.cfg["esp_b"], "link": self.cfg["link"],
                                  "settings": self.known})

    @property
    def active(self):
        return self.topo.active

    def ip(self, i):
        v = self.cfg[f"esp_{i.lower()}"].strip()
        if not v:
            v = str(load_json(BASE / "gui_config.json", {}).get(f"esp_{i.lower()}", "")).strip()
        return v

    def base(self, i):
        return board_base(self.ip(i))

    def poll(self):
        while True:
            t0 = time.time()
            futs = {i: self.pool.submit(self.fetch, i) for i in self.active}
            for i in "AB":
                if i not in self.active:
                    self.live[i] = None
            for i, f in futs.items():
                try:
                    self.live[i] = f.result()
                except Exception as e:
                    self.live[i] = {"ok": False, "error": f"{type(e).__name__}: {e}", "t": time.time()}
            time.sleep(max(0.2, 1.0 - (time.time() - t0)))

    def fetch(self, i):
        now = time.time()
        if self.demo:
            return self.demo_state(i, now)
        base = self.base(i)
        if not base:
            return {"ok": False, "error": "no IP entered", "t": now}
        try:
            r = requests.get(base + "/state", timeout=1.5)
            d = r.json() if r.status_code == 200 else None
        except (requests.RequestException, ValueError) as e:
            return {"ok": False, "error": f"unreachable ({type(e).__name__})", "t": now}
        if not isinstance(d, dict) or "phase" not in d:
            return {"ok": False, "error": "not the traffic-light firmware (check the IP)", "t": now}
        belt = d.get("belt")
        res = {"ok": True, "phase": d["phase"], "remaining": d.get("remaining_s"), "belt": belt, "t": now}
        if not isinstance(belt, dict) or "speed_n" not in belt:
            res["old_firmware"] = True
        else:
            self.adopt(i, belt)
        return res

    def adopt(self, i, belt):
        try:
            s = clean({k: belt[k] for k in DEFAULT_BOARD if k in belt})
        except ValueError:
            return
        with self.lock:
            if any(self.known[i].get(k) != v for k, v in s.items()):
                self.known[i].update(s)
                self.save()

    def demo_state(self, i, now):
        total = sum(d for _, d in DEMO_CYCLE)
        pos = (now - self.sim["t0"] + (0 if i == "A" else 7)) % total
        phase, remaining = "ALL_RED", 0.0
        for name, dur in DEMO_CYCLE:
            if pos < dur:
                phase, remaining = name, dur - pos
                break
            pos -= dur
        s = self.known[i]
        t0, only = self.sim["test"][i]
        elapsed = now - t0
        order = list(LANES) if only is None else [only]
        testing = elapsed < len(order) * TEST_SECONDS and not self.sim["estop"]
        belt = dict(s)
        for l in LANES:
            if self.sim["estop"]:
                v = 0
            elif testing:
                v = s[f"speed_{l}"] if order[int(elapsed // TEST_SECONDS)] == l else 0
            else:
                v = demo_target(s, phase, l)
            belt[f"now_{l}"] = v
        belt.update(estop=self.sim["estop"], test=testing)
        return {"ok": True, "phase": phase, "remaining": round(remaining, 1), "belt": belt, "t": now}

    def send(self, i, params, timeout=2.5):
        if self.demo:
            return True, "demo: nothing sent"
        base = self.base(i)
        if not base:
            return False, "no IP entered"
        try:
            r = requests.get(base + "/motor", params=params, timeout=timeout)
        except requests.RequestException as e:
            return False, f"unreachable ({type(e).__name__})"
        if r.status_code == 404:
            return False, "this board's firmware has no belt control yet. Re-flash the updated Intersection .ino (four-lane version)"
        if r.status_code != 200:
            return False, f"{r.status_code} {r.text.strip()[:80]}"
        try:
            r.json()
        except ValueError:
            return False, "unexpected reply from the board"
        return True, "applied"

    def send_many(self, jobs):
        futs = {i: self.pool.submit(self.send, i, p) for i, p in jobs.items()}
        out = []
        for i, f in futs.items():
            ok, msg = f.result()
            out.append({"inter": i, "ok": ok, "msg": msg})
        return out

    def apply(self, inter, settings):
        targets = list(self.active) if (self.cfg["link"] and len(self.active) == 2) else [inter]
        results = self.send_many({i: to_params(settings) for i in targets})
        for r in results:
            if r["ok"]:
                with self.lock:
                    self.known[r["inter"]].update(settings)
                    self.save()
            else:
                log(f"Board {r['inter']}: {r['msg']}")
        log(f"Set {', '.join(targets)}: " + ", ".join(f"{k}={v}" for k, v in settings.items()) +
            ("" if all(r["ok"] for r in results) else "  (NOT applied everywhere)"))
        return results

    def estop(self, on):
        if self.demo:
            self.sim["estop"] = on
        targets = [i for i in "AB" if i in self.active or self.ip(i)]
        results = self.send_many({i: {"estop": int(on)} for i in targets})
        for r in results:
            r["inactive"] = r["inter"] not in self.active
        used = [r for r in results if not r["inactive"]]
        log(("EMERGENCY STOP" if on else "Resume belts") +
            ("" if all(r["ok"] for r in used) else "  (NOT confirmed on every board!)") +
            "".join(f"  (board {r['inter']} is not in use and did not answer)" for r in results if r["inactive"] and not r["ok"]))
        return used + [r for r in results if r["inactive"]]

    def test(self, inter, lane=None):
        if self.demo:
            self.sim["test"][inter] = (time.time(), lane)
        params = {"test": TEST_SECONDS}
        if lane is not None:
            params["test_lane"] = LANES.index(lane)
        results = self.send_many({inter: params})
        if lane is None:
            log(f"Belt test on {inter}: N, S, E, W belts in turn, {TEST_SECONDS} s each")
        else:
            log(f"Belt test on {inter}: {LANE_NAMES[lane]} belt, {TEST_SECONDS} s")
        return results

    def check(self, value):
        base = board_base(value)
        if self.demo:
            return {"ok": True, "msg": "demo board (simulated)"}
        if not base:
            return {"ok": False, "msg": "no IP entered"}
        try:
            r = requests.get(base + "/state", timeout=2.5)
        except requests.RequestException as e:
            return {"ok": False, "msg": f"unreachable ({type(e).__name__}). Check the IP shown in the board's serial "
                                        "monitor, and that this PC and the board are on the same Wi-Fi."}
        try:
            d = r.json() if r.status_code == 200 else None
        except ValueError:
            d = None
        if not isinstance(d, dict) or "phase" not in d:
            return {"ok": False, "msg": f"something answered (HTTP {r.status_code}) but it isn't the traffic-light "
                                        "firmware, or it is an older version. Check the IP."}
        if not isinstance(d.get("belt"), dict) or "speed_n" not in d["belt"]:
            return {"ok": False, "msg": "board is online, but its firmware has no four-lane belt control yet. "
                                        "Re-flash the updated Intersection .ino."}
        return {"ok": True, "msg": "board is online and has belt control (nothing was changed)"}

    def state(self):
        now = time.time()
        boards = {}
        for i in self.active:
            lv = self.live[i] or {}
            fresh = bool(lv.get("ok")) and now - lv.get("t", 0) <= 4
            boards[i] = {"ip": self.ip(i), "online": fresh, "phase": lv.get("phase") if fresh else None,
                         "remaining": lv.get("remaining") if fresh else None,
                         "belt": lv.get("belt") if fresh else None,
                         "old_firmware": bool(lv.get("old_firmware")) and fresh,
                         "error": None if fresh else (lv.get("error") or "waiting for first reply"),
                         "settings": self.known[i]}
        return {"demo": self.demo, "monitor": self.monitor, "link": self.cfg["link"] and len(self.active) == 2,
                "network": self.topo.describe(),
                "esp_a": self.cfg["esp_a"] or self.ip("A"), "esp_b": self.cfg["esp_b"] or self.ip("B"),
                "boards": boards, "log": [{"t": t, "m": m} for t, m in list(LOG)[-40:]]}


CTRL = None


def init(demo=False, monitor=False, topo=None):
    global CTRL
    CTRL = Belts(demo=demo, monitor=monitor, topo=topo)
    return bp


def err(msg, code=400):
    return jsonify({"error": msg}), code


@bp.before_request
def csrf_guard():
    if request.method not in ("GET", "HEAD") and request.headers.get("X-Requested-With") != "traffic-gui":
        abort(403)


@bp.route("/belts")
def page():
    return send_file(BASE / "belts.html")


@bp.route("/api/belts/state")
def api_state():
    return jsonify(CTRL.state())


@bp.route("/api/belts/settings", methods=["POST"])
def api_settings():
    b = request.get_json(silent=True) or {}
    inter = b.get("inter")
    if inter not in ("A", "B"):
        return err("inter must be A or B")
    if inter not in CTRL.active:
        return err(f"intersection {inter} is not in use (see Network)")
    try:
        s = clean(b.get("settings") or {})
    except ValueError as e:
        return err(str(e))
    if not s:
        return err("nothing to change")
    return jsonify({"results": CTRL.apply(inter, s)})


@bp.route("/api/belts/estop", methods=["POST"])
def api_estop():
    on = (request.get_json(silent=True) or {}).get("on")
    if not isinstance(on, bool):
        return err("on must be true or false")
    return jsonify({"results": CTRL.estop(on)})


@bp.route("/api/belts/test", methods=["POST"])
def api_test():
    b = request.get_json(silent=True) or {}
    inter, lane = b.get("inter"), b.get("lane")
    if inter not in ("A", "B"):
        return err("inter must be A or B")
    if inter not in CTRL.active:
        return err(f"intersection {inter} is not in use (see Network)")
    if lane is not None and lane not in LANES:
        return err("lane must be n, s, e or w (or left out to test all four)")
    return jsonify({"results": CTRL.test(inter, lane), "seconds": TEST_SECONDS})


@bp.route("/api/belts/config", methods=["POST"])
def api_config():
    b = request.get_json(silent=True) or {}
    new = dict(CTRL.cfg)
    for k in ("esp_a", "esp_b"):
        if k in b:
            v = str(b[k]).strip()
            if re.search(r"\s", v):
                return err(f"'{v}' contains a space: enter just the IP address, like 192.168.1.201")
            new[k] = v
    if "link" in b:
        new["link"] = bool(b["link"])
    CTRL.cfg.update(new)
    CTRL.save()
    return jsonify({"ok": True})


@bp.route("/api/belts/network", methods=["POST"])
def api_network():
    b = request.get_json(silent=True) or {}
    mode, single = b.get("mode"), b.get("single")
    if mode not in ("one", "two"):
        return err("mode must be 'one' or 'two'")
    if mode == "one" and single not in ("A", "B"):
        return err("choose intersection A or B")
    import experiment
    if experiment.experiment_running():
        return err("an experiment is running: stop it before changing the network")
    CTRL.topo.set(mode, single)
    log("Network: " + ("two intersections (A and B)" if CTRL.active == "AB" else f"one intersection ({CTRL.active}) is the whole network"))
    return jsonify(CTRL.topo.describe())


@bp.route("/api/belts/check", methods=["POST"])
def api_check():
    value = str((request.get_json(silent=True) or {}).get("value", "")).strip()
    if re.search(r"\s", value):
        return err(f"'{value}' contains a space: enter just the IP address, like 192.168.1.201")
    return jsonify(CTRL.check(value))
