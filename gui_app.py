# Authors: Adam Oubtrou, William Yin
import argparse
import logging
import math
import os
import re
import socket
import threading
import time
import webbrowser
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path
from urllib.parse import quote, urlsplit

import cv2
import json
import numpy as np
import requests
from flask import Flask, Response, abort, jsonify, request, send_file

from controller import green_seconds, load_controller
from policy import PolicyController, stale_at
from orchestrator import MAX_GREEN_S, MIN_GREEN_S, green_to_ns_ew
from traffic_features import APPROACHES, approaches_of, phase_groups
from topology import Topology, path_for

from expevents import EVENTS
BASE = Path(__file__).resolve().parent
W, H = 1280, 720
LINE_MARGIN = 8
MODEL_INPUT_SIZE = [384, 640]
CAMERA_TIMEOUTS = [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 5000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 5000]
FONT = cv2.FONT_HERSHEY_SIMPLEX
START_DEFAULT = {"cycle_A": 78.0, "green1_frac_A": 38.0 / 66.0, "cycle_B": 97.0, "green1_frac_B": 50.0 / 85.0}

DEFAULTS = {
    "cameras": {a: "" for a in APPROACHES},
    "username": "Traffic", "password": "12345678", "rtsp_path": "/stream2",
    "confidence": 0.49, "window_seconds": 120, "control_interval": 120,
    "esp_a": "", "esp_b": "", "send_enabled": False,
    "max_stale": 2, "max_count_age": 180,
    "clearance_a": 12.0, "clearance_b": 12.0,
    "model": "model.json",
}
DEFAULTS["cameras"].update({"NS_A_SB": "192.168.137.163", "NS_A_NB": "192.168.137.49"})

LOG = deque(maxlen=200)


def log(msg):
    LOG.append((time.time(), str(msg)))
    print(time.strftime("%H:%M:%S"), msg, flush=True)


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


def signed_dist(point, line):
    (x1, y1), (x2, y2) = line
    x, y = point
    num = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)
    return num / (math.hypot(x2 - x1, y2 - y1) or 1.0)


def crossed_line(track_id, centroid, line, confirmed_side):
    d = signed_dist(centroid, line)
    if abs(d) < LINE_MARGIN:
        return False
    side = 1 if d > 0 else -1
    previous = confirmed_side.get(track_id)
    confirmed_side[track_id] = side
    return previous is not None and side != previous


def hide_timestamp_and_logo(image):
    image[0:36, 0:523] = 0
    image[644:720, 0:149] = 0


def camera_url(cfg, value):
    v = (value or "").strip()
    if not v:
        return ""
    if "://" in v:
        return v
    return f"rtsp://{quote(cfg['username'], safe='')}:{quote(cfg['password'], safe='')}@{v}:554{cfg['rtsp_path']}"


class Cam:
    def __init__(self, name):
        self.name = name
        self.inter = name.split("_")[1]
        self.axis = name.split("_")[0]
        self.url = ""
        self.frame = None
        self.stop = threading.Event()
        self.line = None
        self.sides, self.recent, self.tracks = {}, {}, []
        self.crossings = self.frames_seen = self.total = 0
        self.seen = {}
        self.fps, self._n, self._t = 0.0, 0, time.time()
        self.jpeg = self.thumb = None
        self.watchers = 0
        self.demo_tracks = []
        self._placeholder = (None, None)

    @property
    def online(self):
        return self.frame is not None

    def tick_fps(self):
        self._n += 1
        dt = time.time() - self._t
        if dt >= 2:
            self.fps, self._n, self._t = self._n / dt, 0, time.time()

    def reset_tracking(self):
        self.sides, self.recent, self.tracks = {}, {}, []
        self.seen = {}

    def count(self, tracks, now):
        self.tracks = tracks
        self.frames_seen += 1
        if self.line is None:
            return
        line = ((int(self.line[0][0]), int(self.line[0][1])), (int(self.line[1][0]), int(self.line[1][1])))
        logging_on = EVENTS.active
        live = set()
        for t in tracks:
            tid = int(t[4])
            cx, cy = (t[0] + t[2]) / 2, (t[1] + t[3]) / 2
            live.add(tid)
            if logging_on:
                s = self.seen.get(tid)
                if s is None:
                    s = self.seen[tid] = [now, now, False]
                    (x1, y1), (x2, y2) = line
                    d = abs((x2 - x1) * (y1 - cy) - (x1 - cx) * (y2 - y1)) / max(1.0, math.hypot(x2 - x1, y2 - y1))
                    EVENTS.emit("arrive", a=self.name, id=tid, t=round(now, 3), d=round(d))
                s[1] = now
            if crossed_line(tid, (cx, cy), line, self.sides):
                self.crossings += 1
                self.total += 1
                self.recent[tid] = now
                if logging_on:
                    s = self.seen.get(tid)
                    EVENTS.emit("cross", a=self.name, id=tid, t=round(now, 3), first=round(s[0], 3) if s else None)
                    if s:
                        s[2] = True
        if logging_on and self.seen:
            for tid in [k for k, v in self.seen.items() if k not in live and now - v[1] > 2.0]:
                s = self.seen.pop(tid)
                if not s[2]:
                    EVENTS.emit("lost", a=self.name, id=tid, first=round(s[0], 3), last=round(s[1], 3))
        if len(self.sides) > 600:
            live = {int(t[4]) for t in tracks}
            self.sides = {k: v for k, v in self.sides.items() if k in live}
            self.recent = {k: v for k, v in self.recent.items() if now - v < 5}

    def annotate(self, image, now):
        out = image.copy()
        if self.line:
            cv2.line(out, (int(self.line[0][0]), int(self.line[0][1])),
                     (int(self.line[1][0]), int(self.line[1][1])), (0, 0, 255), 3)
        for t in self.tracks:
            x1, y1, x2, y2, tid = (int(v) for v in t[:5])
            color = (0, 165, 255) if now - self.recent.get(tid, 0) < 1.0 else (0, 255, 0)
            cv2.rectangle(out, (x1, y1), (x2, y2), color, 3)
            cv2.putText(out, str(tid), (x1, max(24, y1 - 10)), FONT, 1.0, color, 2)
        return out

    def placeholder(self, text):
        if self._placeholder[0] != text:
            img = np.full((H, W, 3), 28, np.uint8)
            (tw, _), _ = cv2.getTextSize(text, FONT, 1.6, 3)
            cv2.putText(img, text, ((W - tw) // 2, H // 2), FONT, 1.6, (150, 150, 150), 3)
            self._placeholder = (text, cv2.imencode(".jpg", img)[1].tobytes())
        return self._placeholder[1]


def read_real(cam, url, stop):
    while not stop.is_set():
        cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG, CAMERA_TIMEOUTS)
        while not stop.is_set():
            ok, frame = cap.read()
            if not ok:
                break
            cam.frame = frame
        if cam.stop is stop:
            cam.frame = None
        cap.release()
        stop.wait(2)


DEMO_RATES = {"NS_A_SB": 300, "NS_A_NB": 240, "EW_A_WB": 150, "EW_A_EB": 180,
              "NS_B_SB": 330, "NS_B_NB": 270, "EW_B_WB": 200, "EW_B_EB": 220}


def read_demo(cam, stop):
    rng = np.random.default_rng(abs(hash(cam.name)) % 2**32)
    vertical = cam.axis == "NS"
    sign = 1 if cam.name.endswith(("SB", "EB")) else -1
    cars, next_id, last = [], 1, time.time()
    spawn_in = rng.exponential(3600 / DEMO_RATES[cam.name])
    speed = 240.0
    length = H if vertical else W
    while not stop.is_set():
        now = time.time()
        dt, last = now - last, now
        spawn_in -= dt
        if spawn_in <= 0:
            lane = rng.uniform(-60, 60)
            pos = -80.0 if sign > 0 else length + 80.0
            cars.append({"id": next_id, "lane": lane, "pos": pos, "v": speed * rng.uniform(0.8, 1.2),
                         "c": tuple(int(x) for x in rng.integers(90, 230, 3))})
            next_id += 1
            spawn_in = rng.exponential(3600 / DEMO_RATES[cam.name])
        for c in cars:
            c["pos"] += sign * c["v"] * dt
        cars = [c for c in cars if -150 < c["pos"] < length + 150]

        img = np.full((H, W, 3), 45, np.uint8)
        if vertical:
            cv2.rectangle(img, (440, 0), (840, H), (70, 70, 70), -1)
            for y in range(0, H, 60):
                cv2.line(img, (640, y), (640, y + 30), (200, 200, 200), 3)
        else:
            cv2.rectangle(img, (0, 200), (W, 520), (70, 70, 70), -1)
            for x in range(0, W, 60):
                cv2.line(img, (x, 360), (x + 30, 360), (200, 200, 200), 3)
        tracks = []
        for c in cars:
            cx, cy = (640 + c["lane"], c["pos"]) if vertical else (c["pos"], 360 + c["lane"])
            w, h = (70, 120) if vertical else (120, 70)
            x1, y1, x2, y2 = int(cx - w / 2), int(cy - h / 2), int(cx + w / 2), int(cy + h / 2)
            cv2.rectangle(img, (x1, y1), (x2, y2), c["c"], -1)
            tracks.append([x1, y1, x2, y2, c["id"], 0.9, 0, 0])
        cv2.putText(img, f"DEMO {cam.name}", (20, 700), FONT, 1.0, (120, 120, 120), 2)
        cam.demo_tracks = tracks
        cam.frame = img
        stop.wait(1 / 15)
    cam.frame = None


class DemoPipeline:
    ready = True
    device = "demo"

    def track(self, images, online, cams):
        return [list(c.demo_tracks) if on else [] for c, on in zip(cams, online)]

    def reset(self):
        pass


class RealPipeline:
    ready = False

    def __init__(self, cfg):
        self.cfg = cfg
        self.device = ""
        self.error = None

    def build(self):
        from ultralytics import YOLO
        from ultralytics.trackers.byte_tracker import BYTETracker
        from ultralytics.utils import YAML, IterableSimpleNamespace
        from ultralytics.utils.checks import check_yaml
        import torch

        model_file = str(BASE / "best.pt")
        if not Path(model_file).exists():
            raise FileNotFoundError("best.pt not found next to gui_app.py")
        n = len(APPROACHES)
        black = np.zeros((H, W, 3), np.uint8)
        if torch.cuda.is_available():
            self.model, self.device = YOLO(model_file), "cuda"
        else:
            try:
                folder = self._export(YOLO, model_file, n)
                self.model, self.device = YOLO(folder, task="detect"), "intel:gpu"
                try:
                    self.model.predict([black] * n, imgsz=MODEL_INPUT_SIZE, device=self.device,
                                       end2end=False, verbose=False)
                except Exception:
                    self.device = "intel:cpu"
            except Exception as e:
                log(f"OpenVINO path failed ({type(e).__name__}: {e}); using PyTorch on CPU (slower).")
                self.model, self.device = YOLO(model_file), "cpu"
        settings = IterableSimpleNamespace(**YAML.load(check_yaml("bytetrack.yaml")))
        self._make = lambda: BYTETracker(args=settings)
        self.trackers = [self._make() for _ in APPROACHES]
        self.ready = True

    @staticmethod
    def _export(YOLO, model_file, batch):
        folder = Path(model_file).with_name(Path(model_file).stem + "_openvino_model")
        meta_path = folder / "gui_export.json"
        want = {"batch": batch, "imgsz": MODEL_INPUT_SIZE, "mtime": int(os.path.getmtime(model_file))}
        if folder.exists() and load_json(meta_path, None) == want:
            return str(folder)
        log("Exporting best.pt to OpenVINO (one-time, ~1 minute)...")
        out = YOLO(model_file).export(format="openvino", imgsz=MODEL_INPUT_SIZE, batch=batch, end2end=False)
        save_json(Path(out) / "gui_export.json", want)
        return str(out)

    def track(self, images, online, cams):
        results = self.model.predict(images, imgsz=MODEL_INPUT_SIZE, conf=self.cfg["confidence"],
                                     device=self.device, end2end=False, verbose=False)
        out = []
        for i in range(len(cams)):
            if not online[i]:
                out.append([])
                continue
            out.append(self.trackers[i].update(results[i].boxes.cpu().numpy(), images[i]))
        return out

    def reset(self):
        if self.ready:
            self.trackers = [self._make() for _ in APPROACHES]


class Engine:
    def __init__(self, cfg, demo, topo):
        self.cfg, self.demo, self.topo = cfg, demo, topo
        self.cams = {a: Cam(a) for a in APPROACHES}
        self.lines_path = BASE / ("stop_lines_demo.json" if demo else "stop_lines.json")
        self.counts_dir = BASE / ("counts_demo" if demo else "counts")
        self.counts_dir.mkdir(exist_ok=True)
        for name, line in load_json(self.lines_path, {}).items():
            if name in self.cams:
                self.cams[name].line = line
        if demo:
            for cam in self.cams.values():
                if cam.line is None:
                    cam.line = [[340, 420], [940, 420]] if cam.axis == "NS" else [[640, 190], [640, 530]]
        self.counts = {}      
        self.pipeline, self.status = None, "starting"
        self.window_start = None
        self.alive = True

    @property
    def active(self):
        return self.topo.active

    def active_names(self):
        return approaches_of(self.active)

    def start(self):
        self.reconnect()
        if self.demo:
            self.pipeline, self.status = DemoPipeline(), "Demo mode (simulated cameras)"
        else:
            threading.Thread(target=self._load_detector, daemon=True).start()
        threading.Thread(target=self.loop, daemon=True).start()

    def _load_detector(self):
        self.status = "Loading detector (first run exports the model, ~1 min)..."
        pipe = RealPipeline(self.cfg)
        try:
            pipe.build()
        except Exception as e:
            hint = " (install with: pip install ultralytics)" if isinstance(e, ImportError) else ""
            self.status = f"Detector error: {type(e).__name__}: {e}{hint}"
            log(self.status)
            return
        self.pipeline = pipe
        self.status = f"Detector ready on {pipe.device}"
        log(self.status)

    def reconnect(self):
        active = self.active
        for cam in self.cams.values():
            cam.stop.set()
            cam.stop = threading.Event()
            if cam.inter not in active:
                cam.frame, cam.url = None, ""
                cam.reset_tracking()
                continue
            cam.frame, cam.url = None, ("demo" if self.demo else camera_url(self.cfg, self.cfg["cameras"].get(cam.name)))
            cam.reset_tracking()
            if cam.url == "demo":
                threading.Thread(target=read_demo, args=(cam, cam.stop), daemon=True).start()
            elif cam.url:
                threading.Thread(target=read_real, args=(cam, cam.url, cam.stop), daemon=True).start()
        if self.pipeline:
            self.pipeline.reset()

    def set_line(self, name, line):
        cam = self.cams[name]
        cam.line = line
        cam.reset_tracking()
        cam.crossings = 0
        lines = load_json(self.lines_path, {})
        if line is None:
            lines.pop(name, None)
        else:
            lines[name] = line
        save_json(self.lines_path, lines)
        log(f"{name}: stop line {'saved' if line else 'cleared'}")

    def restart_window(self):
        if self.window_start is not None:
            self.window_start = time.time()
        for cam in self.cams.values():
            cam.crossings = cam.frames_seen = 0
        self.counts = {}

    def publish_window(self, now):
        elapsed = max(1.0, now - self.window_start)
        no_line = []
        for cam in self.cams.values():
            if cam.frames_seen > 0 and cam.line is not None:
                cars = cam.crossings
                self.counts[cam.name] = (cars, now)
                self.window_s = elapsed
                save_json(self.counts_dir / f"{cam.name}.json",
                          {"approach": cam.name, "cars": cars, "window_s": elapsed, "updated_at": now})
            elif cam.frames_seen > 0:
                no_line.append(cam.name)
            cam.crossings = cam.frames_seen = 0
        done = ", ".join(f"{n} {v:.0f} cars" for n, (v, _) in self.counts.items())
        log(f"Window done ({elapsed:.0f}s): {done or 'no counts'}")
        if no_line:
            log(f"No stop line set, not counted: {', '.join(no_line)}")
        self.window_span = (self.window_start, now)
        self.window_start = now

    def loop(self):
        black = np.zeros((H, W, 3), np.uint8)
        cams = [self.cams[a] for a in APPROACHES]
        last_thumb = 0.0
        while self.alive:
            t0 = time.time()
            images, online = [], []
            for cam in cams:
                frame = cam.frame
                if frame is None:
                    images.append(black)
                    online.append(False)
                elif self.demo:
                    images.append(frame)
                    online.append(True)
                else:
                    img = cv2.resize(frame, (W, H))
                    hide_timestamp_and_logo(img)
                    images.append(img)
                    online.append(True)

            pipe = self.pipeline
            ready = pipe is not None and pipe.ready
            tracks = [[] for _ in cams]
            if ready and any(online):
                try:
                    tracks = pipe.track(images, online, cams)
                except Exception as e:
                    log(f"Detection error: {type(e).__name__}: {e}")
                    time.sleep(1)
            if ready and self.window_start is None:
                self.window_start = t0

            want_thumb = t0 - last_thumb >= 1.0
            for i, cam in enumerate(cams):
                if online[i]:
                    cam.tick_fps()
                    if ready:
                        cam.count(tracks[i], t0)
                    else:
                        cam.tracks = []
                    if cam.watchers > 0 or want_thumb:
                        shown = cam.annotate(images[i], t0)
                        if cam.watchers > 0:
                            cam.jpeg = cv2.imencode(".jpg", shown, [cv2.IMWRITE_JPEG_QUALITY, 72])[1].tobytes()
                        if want_thumb:
                            small = cv2.resize(shown, (320, 180))
                            cam.thumb = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 55])[1].tobytes()
                else:
                    cam.fps = 0.0
                    text = "NOT IN USE" if cam.inter not in self.active else "NO SIGNAL" if cam.url else "NOT CONFIGURED"
                    cam.jpeg = cam.thumb = cam.placeholder(text)
            if want_thumb:
                last_thumb = t0

            if ready and self.window_start is not None and t0 - self.window_start >= self.cfg["window_seconds"]:
                self.publish_window(t0)
            time.sleep(max(0.0, (1 / 20 if (self.demo or not any(online)) else 0.01) - (time.time() - t0)))


def library():
    names = ["model.json"] if (BASE / "model.json").exists() else []
    models = BASE / "models"
    if models.is_dir():
        names += [f"models/{p.name}" for p in sorted(models.glob("*.json"))]
    return names


def validate_model(path):
    try:
        ctl = load_controller(str(path))
        for a in APPROACHES:
            if a not in ctl.m["train_count_max"]:
                raise KeyError(f"train_count_max has no entry for {a}")
        probe = {a: (8.0 if isinstance(ctl, PolicyController) else 0.4 * float(ctl.m["train_count_max"][a]) * 120 / 3600) for a in APPROACHES}
        out = ctl.choose(probe, window_s=120.0, time_slot=48 if ctl.cfg.get("use_time") else None)
        if out["fallback"]:
            raise ValueError("dry run fell back to default timing: " + out.get("reason", ""))
    except Exception as e:
        raise ValueError(f"{type(e).__name__}: {e}") from None
    c = ctl.cfg
    return ctl, {"clearance_A": c["clearance_s"]["A"], "clearance_B": c["clearance_s"]["B"],
                 "phase1_A": c["phase1_axis"]["A"], "phase1_B": c["phase1_axis"]["B"],
                 "use_time": bool(c.get("use_time")), "sat_flow": c.get("sat_flow"),
                 "max_count": None if isinstance(ctl, PolicyController) else round(max(float(v) for v in ctl.m["train_count_max"].values()))}


def esp_url(value):
    v = (value or "").strip()
    if not v:
        return ""
    return v if v.startswith(("http://", "https://")) else f"http://{v}/set"


def send_timing(url, ns, ew, seq):
    if not url:
        return False, "no URL set"
    try:
        r = requests.get(url, params={"ns": ns, "ew": ew, "sequence": seq}, timeout=3)
        text = r.text.strip()[:80]
        if r.status_code != 200:
            return False, f"{r.status_code} {text}"
        if text.upper().startswith("ACK"):
            return True, text
        return None, "sent, but the board answered without ACK (old firmware?). Re-flash the updated Intersection .ino"
    except requests.RequestException as e:
        return False, f"unreachable ({type(e).__name__})"


class Control:
    def __init__(self, engine, cfg):
        self.engine, self.cfg = engine, cfg
        self.topo = engine.topo
        self._active_seen = self.topo.active
        self.lock = threading.RLock()
        self.ctl, self.model_info = None, {}
        self.load_model(cfg["model"])
        self.current = dict(START_DEFAULT)
        self.sequence = int(time.time())
        self.hist = deque(maxlen=30)                                                      
        self.last, self.esp = None, {"A": None, "B": None}
        self.live = {"A": None, "B": None}
        self.cycle_in_progress = False
        self.light_err = {"A": "", "B": ""}
        self.mode, self.block = "adaptive", None
        self._last_sig = {}
        self.last_nonred = {"A": None, "B": None}                                                                 
        self.green_log = {"A": deque(maxlen=3600), "B": deque(maxlen=3600)}                                                      
        self.demand_baseline = {i: {a: 0 for a in APPROACHES if a[3] == i} for i in "AB"}
        self.demand_decision_t = {"A": None, "B": None}
                                                                          
                                                                             
        self.demand_state = {i: None for i in "AB"}
        self.light_event = {}
                                                                                  
        self.green_counts = {i: {ax: {"active": False, "baseline": 0, "last": 0, "previous": None, "delta": None}
                                 for ax in ("NS", "EW")} for i in "AB"}
                                                                                                      
        demo_now = time.time()
                                                                             
                                                                           
                                                    
        startup_green = self.ctl.cfg.get("startup_green", {
            "A": {"NS": 38, "EW": 28},
            "B": {"NS": 35, "EW": 50},
        })
        self.demo_signals = {
            i: {"phase_idx": 0, "phase_start": demo_now - (7.0 if i == "B" else 0.0),
                "ns": int(startup_green.get(i, {}).get("NS", 30)),
                "ew": int(startup_green.get(i, {}).get("EW", 30)), "pending": None}
            for i in "AB"
        }
        threading.Thread(target=self.poll_lights, daemon=True).start()
        self.next_run = time.time() + max(cfg["control_interval"], cfg["window_seconds"]) + 5
        self.log_path = BASE / ("gui_control_log_demo.csv" if engine.demo else "gui_control_log.csv")
        threading.Thread(target=self.loop, daemon=True).start()

    def model_path(self, name):
        p = (BASE / name).resolve()
        if p.parent not in (BASE, BASE / "models") or p.suffix != ".json" or not p.is_file():
            raise ValueError(f"unknown model file: {name}")
        return p

    def load_model(self, name):
        ctl, info = validate_model(self.model_path(name))
        with self.lock:
            self.ctl, self.model_info = ctl, dict(info, name=name)
            self.current = dict(START_DEFAULT)
        self.cfg["model"] = name
        log(f"Model active: {name}")

    def set_mode(self, mode, block=None):
        if mode not in ("adaptive", "baseline"):
            raise ValueError(mode)
        with self.lock:
            self.mode, self.block = mode, block
            if hasattr(self.ctl, "reset"):
                self.ctl.reset()
            self.current = dict(START_DEFAULT)
        self.engine.restart_window()
        self.cycle(force_default=True)
        self.next_run = time.time() + max(self.cfg["control_interval"], self.cfg["window_seconds"]) + 5

    def loop(self):
        while True:
            time.sleep(0.5)
            if time.time() >= self.next_run:
                self.next_run = time.time() + self.cfg["control_interval"]
                self.cycle_in_progress = True
                try:
                    self.cycle()
                except Exception as e:
                    log(f"Control cycle error: {type(e).__name__}: {e}")
                finally:
                    self.cycle_in_progress = False

    @property
    def active(self):
        return self.topo.active

    def set_network(self, mode, single=None):
        self.topo.set(mode, single)
        self.sync_network()

    def sync_network(self):
        now = self.topo.active
        with self.lock:
            if now == self._active_seen:
                return
            self._active_seen = now
            if hasattr(self.ctl, "reset"):
                self.ctl.reset()
            self.current = dict(START_DEFAULT)
            self.last, self.esp = None, {"A": None, "B": None}
            self.hist.clear()
            for i in "AB":
                self.live[i], self.light_err[i] = None, ""
                self.last_nonred[i] = None
                self.green_log[i].clear()
                self.demand_decision_t[i] = None
                self.demand_state[i] = None
                self.light_event.pop(i, None)
                self._last_sig.pop(i, None)
                for ax in ("NS", "EW"):
                    self.green_counts[i][ax] = {"active": False, "baseline": 0, "last": 0, "previous": None, "delta": None}
        self.engine.reconnect()
        self.engine.restart_window()
        self.next_run = time.time() + max(self.cfg["control_interval"], self.cfg["window_seconds"]) + 5
        log("Network: " + ("two intersections (A and B)" if now == "AB" else f"one intersection ({now}) is the whole network"))

    def poll_lights(self):
        while True:
            t0 = time.time()
            self.sync_network()
            for i in "AB":
                if i not in self.active:
                    self.live[i], self.light_err[i] = None, ""
                    continue
                before = self.light_err[i]
                try:
                    self.live[i] = self.demo_light(i) if self.engine.demo else self.fetch_light(i)
                except Exception as e:
                    self.live[i] = None
                    self.light_err[i] = f"{type(e).__name__}: {e}"
                lv = self.live[i]
                self.update_green_counts(i, lv)
                self.note_green(i, lv)
                if EVENTS.active:
                    sig = None if not lv else (lv.get("phase"), lv.get("ns"), lv.get("ew"), lv.get("pending"), lv.get("flash"), lv.get("fallback"))
                    if sig != self._last_sig.get(i):
                        if sig is None:
                            EVENTS.emit("light_lost", i=i, err=self.light_err[i])
                        else:
                            EVENTS.emit("phase", i=i, phase=sig[0], rem=lv.get("remaining"), ns=sig[1], ew=sig[2], pend=sig[3], flash=sig[4], fb=sig[5])
                        self._last_sig[i] = sig
                if lv and lv.get("phase") not in (None, "ALL_RED", "ALL RED"):
                    self.last_nonred[i] = lv["phase"]
                if lv and lv.get("event") and isinstance(lv.get("event_age"), (int, float)) and lv["event_age"] >= 0:
                    ev_t = time.time() - lv["event_age"]; prev = self.light_event.get(i)
                    if prev is None or lv["event"] != prev[0] or abs(ev_t - prev[1]) > 3:
                        self.light_event[i] = (lv["event"], ev_t)
                        if lv["event"] != "timing accepted":
                            log(f"Board {i}: {lv['event']}")
                if self.light_err[i] != before:                                                                  
                    log(f"Light {i}: {self.light_err[i]}" if self.light_err[i] else f"Light {i}: connected")
            time.sleep(max(0.2, 1.0 - (time.time() - t0)))

    def update_green_counts(self, i, lv):
        if not lv or lv.get("phase") is None:
            return
        for ax in ("NS", "EW"):
            state = self.green_counts[i][ax]
            is_green = lv.get("phase") == f"{ax}_GREEN"
            if is_green and not state["active"]:
                state["baseline"] = sum(cam.total for cam in self.engine.cams.values()
                                         if cam.inter == i and cam.axis == ax)
                state["active"] = True
            elif not is_green and state["active"]:
                total = sum(cam.total for cam in self.engine.cams.values()
                            if cam.inter == i and cam.axis == ax)
                completed = max(0, total - state["baseline"])
                state["previous"] = state["last"] if state["last"] is not None else None
                state["delta"] = None if state["previous"] is None else completed - state["previous"]
                state["last"] = completed
                state["active"] = False

    def green_count_snapshot(self, i, ax):
        state = self.green_counts[i][ax]
        total = sum(cam.total for cam in self.engine.cams.values()
                    if cam.inter == i and cam.axis == ax)
        count = max(0, total - state["baseline"]) if state["active"] else state["last"]
        return {"count": count, "active": state["active"], "delta": state["delta"]}

    def note_green(self, i, lv):
        now = time.time(); last = getattr(self, "_green_t", {}).get(i)
        self.__dict__.setdefault("_green_t", {})[i] = now
        if not lv or last is None or lv.get("flash"):
            return
        dt = min(now - last, 2.0)
        ph = str(lv.get("phase", "")).replace(" ", "_")
        yf = (self.ctl.cfg if self.ctl else {}).get("yellow_speed_frac", 0.4)
        w = {"NS_GREEN": ("NS", 1.0), "NS_YELLOW": ("NS", yf), "EW_GREEN": ("EW", 1.0), "EW_YELLOW": ("EW", yf)}.get(ph)
        self.green_log[i].append((now, dt, w[0] if w else None, w[1] if w else 0.0))

    def green_share(self, span):
        out = {}
        if not span:
            return out
        t0, t1 = span; W = max(t1 - t0, 1.0)
        for i in "AB":
            rows = [r for r in self.green_log[i] if t0 < r[0] <= t1]
            if sum(r[1] for r in rows) < 0.8 * W:                                                                     
                continue
            for ax in ("NS", "EW"):
                out[(i, ax)] = sum(r[1] * r[3] for r in rows if r[2] == ax) / W
        return out

    def fetch_light(self, i):
        base = esp_base(self.cfg[f"esp_{i.lower()}"])
        if not base:
            self.light_err[i] = "no ESP32 address entered"
            return None
        try:
            r = requests.get(base.rstrip("/") + "/state", timeout=1.0)
            d = r.json() if r.status_code == 200 else None
        except requests.RequestException as e:
            self.light_err[i] = f"unreachable ({type(e).__name__}). Check the IP in the board's serial monitor and that this PC is on the same Wi-Fi"
            return None
        except ValueError:
            self.light_err[i] = "answered, but not with traffic-light data. Check the IP"
            return None
        if not isinstance(d, dict) or "phase" not in d:
            self.light_err[i] = f"answered (HTTP {r.status_code}), but it isn't the traffic-light firmware. Check the IP"
            return None
        self.light_err[i] = ""
        return {"phase": d["phase"], "remaining": d.get("remaining_s"), "ns": d.get("ns_green_s"),
                "ew": d.get("ew_green_s"), "flash": bool(d.get("flash")), "t": time.time(),
                "pending": bool(d.get("pending")), "fallback": bool(d.get("fallback")), "event": str(d.get("last_event") or ""), "event_age": d.get("event_age_s")}

    def demo_light(self, i):
        sig = self.demo_signals[i]
        last = self.last.get(i) if self.last else None
        clr = float(last["clearance"]) if last else 12.0
                                                                                       
        yel = max(1, round(clr / 2 - 2))
        red = 2
        phases = ("NS_GREEN", "NS_YELLOW", "ALL_RED", "EW_GREEN", "EW_YELLOW", "ALL_RED")
        now = time.time()

        def duration(index):
            return (sig["ns"] if index == 0 else yel if index in (1, 4) else
                    red if index in (2, 5) else sig["ew"])

                                                                                 
                                                                             
        while now - sig["phase_start"] >= duration(sig["phase_idx"]):
            sig["phase_start"] += duration(sig["phase_idx"])
            sig["phase_idx"] = (sig["phase_idx"] + 1) % len(phases)
            if sig["phase_idx"] == 0 and sig["pending"] is not None:
                sig["ns"], sig["ew"] = sig["pending"]
                sig["pending"] = None

        phase = phases[sig["phase_idx"]]
        remaining = max(0.0, duration(sig["phase_idx"]) - (now - sig["phase_start"]))
        return {"phase": phase, "remaining": round(remaining, 1), "ns": sig["ns"], "ew": sig["ew"],
                "pending": sig["pending"] is not None, "flash": False, "t": now}

    def read_counts(self):
        now, counts, stale = time.time(), {}, []
        max_age = max(self.cfg["max_count_age"], 1.5 * self.cfg["window_seconds"])
        in_use = set(self.engine.active_names())
        for a in APPROACHES:
            v = self.engine.counts.get(a)
            if a in in_use and v and now - v[1] <= max_age and math.isfinite(v[0]):
                counts[a] = v[0]
            else:
                counts[a] = 0.0
                if a in in_use:
                    stale.append(a)
        return counts, stale

    def clearance(self):
        clr = {"A": self.cfg["clearance_a"], "B": self.cfg["clearance_b"]}
        for i in "AB":
            if clr[i] is None:
                clr[i] = self.ctl.cfg["clearance_s"][i]
        return clr

    @staticmethod
    def _hist_row(i, counts, stale, res, fallback):
        hold = bool(fallback or stale_at(i, stale))                                            

        def cars(ax):
            return None if hold else round(sum(counts[a] for a in APPROACHES if a[3] == i and a[:2] == ax))
        return {"ns": res[i]["ns"], "ew": res[i]["ew"], "cars_ns": cars("NS"), "cars_ew": cars("EW"), "hold": hold}

    def cycle(self, force_default=False):
        with self.lock:
            ctl = self.ctl
            active = self.active
            counts, stale = self.read_counts()
            eff = {}
            norm = {}
            if force_default or self.mode == "baseline":
                cmd = dict(ctl.default, fallback=False, reason="baseline plan")
            elif len(stale) > self.cfg["max_stale"]:
                cmd = dict(ctl.default, fallback=True,
                           reason=f"{len(stale)} approaches have no fresh count ({', '.join(stale)})")
            else:
                slot = None
                if ctl.cfg.get("use_time"):
                    n = datetime.now()
                    slot = int((n.hour * 60 + n.minute) / 15)
                eff = self.green_share(getattr(self.engine, "window_span", None))
                norm = {}
                if ctl.cfg.get("belt_mode"):
                    for i in active:
                        for k, grp in enumerate(phase_groups(i, ctl.cfg["phase1_axis"][i])):
                            ax = grp[0].split("_")[0]
                            sh = eff.get((i, ax))
                            if sh is None:
                                sh = getattr(ctl, "prev", {}).get((i, k))
                            if sh is not None:
                                norm[(i, ax)] = max(float(sh), 0.15)
                cmd = ctl.choose(counts, window_s=getattr(self.engine, 'window_s', self.cfg['window_seconds']), time_slot=slot, current=self.current, stale=stale, eff=eff, active=active)
                if not cmd["fallback"]:
                    self.current = {k: cmd[k] for k in START_DEFAULT}
            clr = self.clearance()
            res = {"t": time.time(), "model": self.model_info["name"], "fallback": cmd["fallback"],
                   "reason": cmd.get("reason", ""), "stale": stale, "counts": counts,
                   "pred": cmd.get("pred_wait_s"), "pred_default": cmd.get("pred_wait_default_s"),
                   "norm": {f"{k[0]}_{k[1]}": v for k, v in norm.items()}}
            for i in active:
                g1, g2 = green_seconds(cmd[f"cycle_{i}"], cmd[f"green1_frac_{i}"], clr[i])
                ns, ew = green_to_ns_ew(g1, g2, ctl.cfg["phase1_axis"][i])
                ns, ew = (min(MAX_GREEN_S, max(MIN_GREEN_S, int(v))) for v in (ns, ew))
                res[i] = {"ns": ns, "ew": ew, "clearance": clr[i], "cycle": ns + ew + clr[i]}
                dm = cmd.get(f"demand_{i}")
                if dm is not None:
                    d1, d2 = dm
                    nsd, ewd = (d1, d2) if ctl.cfg["phase1_axis"][i] == "NS" else (d2, d1)
                    res.setdefault("demand", {})[i] = {"NS": nsd, "EW": ewd}
                    res["order_margin"] = float(ctl.cfg.get("order_margin", 0.0)) if ctl.cfg.get("enforce_order", True) else 1.0
            sending = self.cfg["send_enabled"] and not self.engine.demo
            if sending:
                self.sequence += 1
            for i in active:
                if sending:
                    ok, msg = send_timing(esp_url(self.cfg[f"esp_{i.lower()}"]), res[i]["ns"], res[i]["ew"], self.sequence)
                    self.esp[i] = {"ok": ok, "msg": msg, "t": time.time(), "sent": True}
                    EVENTS.emit("send", i=i, ok=ok, msg=msg, ns=res[i]["ns"], ew=res[i]["ew"])
                    if ok is not True:
                        log(f"ESP32 {i}: {msg}")
                else:
                    self.esp[i] = {"ok": None, "msg": "monitor only: not sent", "t": time.time(), "sent": False}
            res["sent"] = sending
            self.last = res
            EVENTS.emit("window", mode=("reset" if force_default else self.mode), block=self.block, fb=bool(cmd["fallback"]),
                        stale=list(stale), counts={a: round(counts[a], 2) for a in APPROACHES}, sent=bool(sending),
                        plan={i: [res[i]["ns"], res[i]["ew"]] for i in active}, network=active,
                        eff={f"{k[0]}_{k[1]}": round(v, 3) for k, v in (eff or {}).items()})
                                                                               
                                                                               
                                                                    
            for i in active:
                self.demand_baseline[i] = {a: self.engine.cams[a].total for a in APPROACHES if a[3] == i}
                self.demand_decision_t[i] = res["t"]
                self.demand_state[i] = {
                    "last_t": res["t"],
                    "last_total": dict(self.demand_baseline[i]),
                    "counts": {"NS": 0, "EW": 0},
                    "adjusted": {"NS": 0.0, "EW": 0.0},
                }
            if self.engine.demo:
                                                                                 
                                                                                  
                for i in active:
                    self.demo_signals[i]["pending"] = (res[i]["ns"], res[i]["ew"])
            self.hist.append({"t": res["t"], **{i: self._hist_row(i, counts, stale, res, cmd["fallback"]) for i in active}})
        log("Control: " + " | ".join(f"{i} ns={res[i]['ns']}s ew={res[i]['ew']}s" for i in active) +
            f"{' [DEFAULT: ' + res['reason'] + ']' if res['fallback'] else ''}{' (sent)' if sending else ' (not sent)'}")
        if not self.log_path.exists():
            self.log_path.write_text("t,fallback,stale,sent," + ",".join(APPROACHES) + ",ns_A,ew_A,ns_B,ew_B\n")
        with open(self.log_path, "a") as f:
            f.write(",".join([str(res["t"]), str(res["fallback"]), str(len(stale)), str(sending)] +
                             [f"{counts[a]:.1f}" for a in APPROACHES] +
                             [str(res[i][k]) if i in active else "" for i in "AB" for k in ("ns", "ew")]) + "\n")


app = Flask(__name__)
app.config["MAX_CONTENT_LENGTH"] = 5 * 1024 * 1024
ENGINE = CONTROL = CFG = CFG_PATH = TOPO = None
ALLOWED_HOSTS = {"localhost", "127.0.0.1", "::1"}


@app.before_request
def guard():
    if ALLOWED_HOSTS and urlsplit("//" + request.host).hostname not in ALLOWED_HOSTS:
        abort(403)
    if request.method not in ("GET", "HEAD") and request.headers.get("X-Requested-With") != "traffic-gui":
        abort(403)


def cam_or_404(name):
    if name not in ENGINE.cams:
        abort(404)
    return ENGINE.cams[name]


def err(msg, code=400):
    return jsonify({"error": msg}), code


@app.route("/")
def index():
    return send_file(BASE / "gui.html")


@app.route("/stream/<name>")
def stream(name):
    cam = cam_or_404(name)

    def gen():
        cam.watchers += 1
        try:
            last = None
            while True:
                jp = cam.jpeg
                if jp is not None and jp is not last:
                    last = jp
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jp)) + jp + b"\r\n"
                time.sleep(0.04)
        finally:
            cam.watchers -= 1

    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame", headers={"Cache-Control": "no-store"})


@app.route("/thumb/<name>.jpg")
def thumb(name):
    cam = cam_or_404(name)
    if cam.thumb is None:
        abort(404)
    return Response(cam.thumb, mimetype="image/jpeg", headers={"Cache-Control": "no-store"})


@app.route("/snapshot/<name>.jpg")
def snapshot(name):
    cam = cam_or_404(name)
    frame = cam.frame
    if frame is None:
        abort(404)
    img = frame if ENGINE.demo else cv2.resize(frame, (W, H))
    return Response(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes(),
                    mimetype="image/jpeg", headers={"Cache-Control": "no-store"})


@app.route("/api/camera/<name>/line", methods=["POST", "DELETE"])
def api_line(name):
    cam_or_404(name)
    if request.method == "DELETE":
        ENGINE.set_line(name, None)
        return jsonify({"ok": True})
    pts = (request.get_json(silent=True) or {}).get("points")
    try:
        (x1, y1), (x2, y2) = [[float(v) for v in p] for p in pts]
    except (TypeError, ValueError):
        return err("need two [x, y] points")
    if not (0 <= x1 <= W and 0 <= x2 <= W and 0 <= y1 <= H and 0 <= y2 <= H):
        return err("points must be inside the 1280x720 frame")
    if math.hypot(x2 - x1, y2 - y1) < 20:
        return err("the two points are too close together")
    ENGINE.set_line(name, [[round(x1), round(y1)], [round(x2), round(y2)]])
    return jsonify({"ok": True})


def public_config():
    c = {k: v for k, v in CFG.items() if k != "password"}
    c["password_set"] = bool(CFG.get("password"))
    c["network"] = TOPO.describe()
    return c


@app.route("/api/network", methods=["GET", "POST"])
def api_network():
    if request.method == "GET":
        return jsonify(TOPO.describe())
    body = request.get_json(silent=True) or {}
    mode, single = body.get("mode"), body.get("single")
    if mode not in ("one", "two"):
        return err("mode must be 'one' or 'two'")
    if mode == "one" and single not in ("A", "B"):
        return err("choose intersection A or B")
    import experiment
    if experiment.experiment_running():
        return err("an experiment is running: stop it before changing the network")
    CONTROL.set_network(mode, single)
    return jsonify(TOPO.describe())


@app.route("/api/config", methods=["GET", "POST"])
def api_config():
    if request.method == "GET":
        return jsonify(public_config())
    body = request.get_json(silent=True) or {}
    new = dict(CFG)
    try:
        if "cameras" in body:
            new["cameras"] = {a: str(body["cameras"].get(a, CFG["cameras"].get(a, ""))).strip() for a in APPROACHES}
        for k in ("username", "rtsp_path", "esp_a", "esp_b"):
            if k in body:
                new[k] = str(body[k]).strip()
        for v in list(new["cameras"].values()) + [new["esp_a"], new["esp_b"]]:
            if re.search(r"\s", v):
                return err(f"'{v}' contains a space: enter just the IP address, like 192.168.1.201")
        for host, names in duplicate_cameras({a: v for a, v in new["cameras"].items() if a in ENGINE.active_names()}):
            log(f"WARNING: camera {host} is set for {', '.join(names)}. Fine if one camera really sees both "
                "directions with separate counting lines; otherwise the same view is counted twice.")
        if body.get("password"):
            new["password"] = str(body["password"])
        if "confidence" in body:
            new["confidence"] = min(0.95, max(0.05, float(body["confidence"])))
        for k, lo, hi in (("window_seconds", 10, 600), ("control_interval", 10, 300), ("max_stale", 0, 8)):
            if k in body:
                new[k] = min(hi, max(lo, int(body[k])))
        for k in ("clearance_a", "clearance_b"):
            if k in body:
                new[k] = None if body[k] in (None, "") else min(30.0, max(0.0, float(body[k])))
        if "send_enabled" in body:
            new["send_enabled"] = bool(body["send_enabled"])
    except (TypeError, ValueError, AttributeError) as e:
        return err(f"bad value: {e}")
    missing = [i for i in ENGINE.active if not new[f"esp_{i.lower()}"]]
    if new["send_enabled"] and missing:
        return err(("enter and save both ESP32 IPs" if len(ENGINE.active) == 2 else f"enter and save the ESP32 IP for intersection {ENGINE.active}")
                   + " before turning on Send to lights")
    cams_changed = any(new[k] != CFG[k] for k in ("cameras", "username", "password", "rtsp_path"))
    if ENGINE.demo:
        new["send_enabled"] = False
    CFG.update(new)
    save_json(CFG_PATH, CFG)
    if cams_changed:
        ENGINE.reconnect()
        log("Camera settings changed: reconnecting")
    if "send_enabled" in body:
        log("Send to lights: " + ("ON" if CFG["send_enabled"] else "OFF (monitor only)"))
    return jsonify(public_config())


@app.route("/api/control/run", methods=["POST"])
def api_run():
    CONTROL.next_run = 0
    return jsonify({"ok": True})


@app.route("/api/models")
def api_models():
    return jsonify({"active": CONTROL.model_info, "files": library()})


@app.route("/api/model", methods=["POST"])
def api_model_upload():
    f = request.files.get("file")
    if not f or not f.filename:
        return err("no file chosen")
    stem = re.sub(r"[^A-Za-z0-9._-]", "_", Path(f.filename).name)
    if not stem.lower().endswith(".json"):
        return err("pick a .json file")
    (BASE / "models").mkdir(exist_ok=True)
    dest = BASE / "models" / stem
    if dest.exists():
        dest = dest.with_name(f"{dest.stem}_{datetime.now():%Y%m%d_%H%M%S}.json")
    f.save(dest)
    try:
        validate_model(dest)
    except ValueError as e:
        dest.unlink(missing_ok=True)
        return err(f"not a usable model: {e}")
    CONTROL.load_model(f"models/{dest.name}")
    save_json(CFG_PATH, CFG)
    return jsonify({"active": CONTROL.model_info, "files": library()})


@app.route("/api/model/activate", methods=["POST"])
def api_model_activate():
    try:
        CONTROL.load_model((request.get_json(silent=True) or {}).get("name", ""))
    except ValueError as e:
        return err(str(e))
    save_json(CFG_PATH, CFG)
    return jsonify({"active": CONTROL.model_info, "files": library()})


def rule_check(last, inter):
    if not last:
        return {"state": "wait"}
    if last["fallback"] or stale_at(inter, last["stale"]):
        return {"state": "hold"}
    cars = {ax: round(sum(last["counts"][a] for a in APPROACHES if a[3] == inter and a[:2] == ax)) for ax in ("NS", "EW")}
    green = {"NS": last[inter]["ns"], "EW": last[inter]["ew"]}
    dmc = (last.get("demand") or {}).get(inter)
    if dmc is not None:
        tot = dmc["NS"] + dmc["EW"]
        gap = abs(dmc["NS"] - dmc["EW"]) / tot if tot > 1e-9 else 0.0
        out = {"cars": cars, "green": green, "threshold": max(2, round(4 * CFG["window_seconds"] / 120)), "more": None}
        if gap <= last.get("order_margin", 0.0):
            out["state"] = "lopsided" if abs(green["NS"] - green["EW"]) >= 20 else "even"
            return out
        more = "NS" if dmc["NS"] > dmc["EW"] else "EW"
        less = "EW" if more == "NS" else "NS"
        out["more"] = more
        out["state"] = "ok" if green[more] >= green[less] else "violation"
        return out
    thr = max(2, round(4 * CFG["window_seconds"] / 120))                                                          
    raw = {ax: sum(last["counts"][a] for a in APPROACHES if a[3] == inter and a[:2] == ax) for ax in ("NS", "EW")}
    norm = last.get("norm") or {}
    sh = {ax: norm.get(f"{inter}_{ax}") for ax in ("NS", "EW")}
    # Belt mode: the controller compares demand per green second (count / last green share), not raw counts.
    demand = {ax: raw[ax] / sh[ax] if sh[ax] else raw[ax] for ax in ("NS", "EW")}
    scale = (raw["NS"] + raw["EW"]) / max(demand["NS"] + demand["EW"], 1e-9) if all(sh.values()) else 1.0
    demand = {ax: demand[ax] * scale for ax in demand}
    diff = demand["NS"] - demand["EW"]
    out = {"cars": cars, "green": green, "threshold": thr, "more": None}
    if abs(diff) < thr:
        out["state"] = "lopsided" if abs(green["NS"] - green["EW"]) >= 20 else "even"
        return out
    more = "NS" if diff > 0 else "EW"
    less = "EW" if more == "NS" else "NS"
    out["more"] = more
    out["state"] = "ok" if green[more] >= green[less] else "violation"
    return out


def lane_dir(name):
    return {"SB": "Southbound", "NB": "Northbound", "WB": "Westbound", "EB": "Eastbound"}.get(name.split("_")[2], name)


@app.route("/demo")
def demo_page():
    return send_file(BASE / "gui_demo.html")


@app.route("/api/demo")
def api_demo():
    now = time.time()
    last = CONTROL.last
    inters = {}
    for i in ENGINE.active:
        lanes = {}
        for ax in ("NS", "EW"):
            cams = []
            for a in APPROACHES:
                if a[3] != i or a[:2] != ax:
                    continue
                cam = ENGINE.cams[a]
                cams.append({"name": a, "dir": lane_dir(a), "configured": bool(cam.url), "online": cam.online,
                             "stale": bool(last) and a in last["stale"],
                             "last": None if not last else round(last["counts"].get(a, 0)),
                             "live": cam.crossings if (cam.online and cam.line) else None})
            lasts = [c["last"] for c in cams if c["last"] is not None]
            lives = [c["live"] for c in cams if c["live"] is not None]
            green_count = CONTROL.green_count_snapshot(i, ax)
            lanes[ax] = {"cams": cams, "cars": sum(lasts) if lasts else None, "so_far": sum(lives) if lives else None,
                         "live_count": green_count["count"], "counting_green": green_count["active"],
                         "count_delta": green_count["delta"],
                         "missing": any(c["stale"] for c in cams)}
        lv = CONTROL.live.get(i)
        live = None
        if lv and now - lv["t"] <= 4:
            live = {"phase": lv["phase"], "remaining": lv["remaining"], "flash": lv["flash"], "ns": lv["ns"], "ew": lv["ew"],
                    "pending": lv.get("pending"), "after": CONTROL.last_nonred.get(i)}
                                                                          
                                                                            
                                                                              
                                                                     
        adjusted = None
        decision_counts = None
        decision_t = CONTROL.demand_decision_t.get(i) if CONTROL else None
        if CONTROL.ctl and isinstance(CONTROL.ctl, PolicyController) and decision_t is not None:
            approaches = [a for a in APPROACHES if a[3] == i]
            all_ready = len(approaches) == 4 and all(
                ENGINE.cams[a].online and ENGINE.cams[a].line is not None for a in approaches)
            if all_ready:
                with CONTROL.lock:
                    state = CONTROL.demand_state.get(i)
                    if state is None or state.get("last_t", 0) < decision_t:
                        baseline_now = {a: ENGINE.cams[a].total for a in approaches}
                        state = {"last_t": decision_t, "last_total": baseline_now,
                                 "counts": {"NS": 0, "EW": 0}, "adjusted": {"NS": 0.0, "EW": 0.0}}
                        CONTROL.demand_state[i] = state
                    sample_t = now
                    span_start = state["last_t"]
                    span_seconds = max(sample_t - span_start, 0.0)
                    if span_seconds >= 0.2:
                        measured = CONTROL.green_share((span_start, sample_t))
                        groups = phase_groups(i, CONTROL.ctl.cfg["phase1_axis"][i])
                        for axis in ("NS", "EW"):
                            delta = 0
                            for a in approaches:
                                if a[:2] == axis:
                                    current_total = ENGINE.cams[a].total
                                    delta += max(0, current_total - state["last_total"].get(a, current_total))
                                    state["last_total"][a] = current_total
                            state["counts"][axis] += delta
                            share = (measured or {}).get((i, axis))
                            if share is None:
                                group_index = next((k for k, group in enumerate(groups) if group[0][:2] == axis), None)
                                share = CONTROL.ctl.prev.get((i, group_index), 0.5) if group_index is not None else 0.5
                                                                              
                                                                                    
                            state["adjusted"][axis] += delta / max(float(share), 0.15)
                        state["last_t"] = sample_t
                    adjusted = dict(state["adjusted"])
                    decision_counts = dict(state["counts"])
        inters[i] = {"present": any(c["configured"] for ax in lanes.values() for c in ax["cams"]),
                     "lanes": lanes, "plan": last.get(i) if last else None, "live": live,
                     "rule": rule_check(last, i), "adjusted": adjusted,
                     "decision_counts": decision_counts, "decision_t": decision_t}
    return jsonify({"now": now, "demo": ENGINE.demo, "send": bool(CFG["send_enabled"] and not ENGINE.demo),
                    "evaluating": bool(CONTROL.cycle_in_progress), "window": CFG["window_seconds"],
                    "window_s": round(getattr(ENGINE, "window_s", CFG["window_seconds"])),
                    "interval": CFG["control_interval"], "next_in": max(0, CONTROL.next_run - now),
                    "inters": inters, "history": list(CONTROL.hist), "network": TOPO.describe()})


def build_alerts(now, cams, last):
    out = []

    def add(level, key, msg):
        out.append({"level": level, "key": key, "msg": msg})

    if "error" in (ENGINE.status or "").lower():
        add("bad", "detector", ENGINE.status)
    for c in cams:
        if not c["configured"]:
            add("warn", "cfg-" + c["name"], f"{c['name']}: no camera address entered")
        elif not c["online"]:
            add("bad", "off-" + c["name"], f"{c['name']}: no camera signal")
        elif not c["line"]:
            add("warn", "line-" + c["name"], f"{c['name']}: no stop line set, so nothing is counted")
    if last:
        if last["fallback"]:
            add("bad", "fallback", "Using default timing: " + (last.get("reason") or "see log"))
        elif last["stale"]:
            add("warn", "stale", f"No fresh count for {', '.join(last['stale'])}; " + ("their intersections keep" if len(ENGINE.active) == 2 else "the intersection keeps") + " the current timing")
        for i in ENGINE.active:
            r = rule_check(last, i)
            if r["state"] == "lopsided":
                add("warn", f"rule-{i}", f"Evaluator screen, intersection {i}: traffic is similar ({r['cars']['NS']} vs {r['cars']['EW']} cars) "
                    f"but green is {r['green']['NS']} s vs {r['green']['EW']} s")
            if r["state"] == "violation":
                m, o = r["more"], ("EW" if r["more"] == "NS" else "NS")
                add("warn", f"rule-{i}", f"Evaluator screen, intersection {i}: {m} has more demand per green second (cars counted {r['cars'][m]} vs {r['cars'][o]}) "
                    f"but gets {r['green'][m]} s of green vs {r['green'][o]} s")
        age = now - last["t"]
        if age > 2 * CFG["control_interval"] + 10:
            add("bad", "stalled", f"No new timing for {round(age)} s. The control loop may be stuck")
    sending = CFG["send_enabled"] and not ENGINE.demo
    for i in ENGINE.active:
        if ENGINE.demo:
            break
        e = CONTROL.esp.get(i)
        if sending and e and e.get("sent"):
            if e.get("ok") is False:
                add("bad", f"esp-{i}", f"Intersection {i}: timing not accepted ({e['msg']})")
            elif e.get("ok") is None:
                add("warn", f"ack-{i}", f"Intersection {i}: {e['msg']}")
        lv = CONTROL.live.get(i)
        if lv is None or now - lv["t"] > 4:
            if sending or CFG.get(f"esp_{i.lower()}"):
                add("bad" if sending else "warn", f"light-{i}", f"Intersection {i} board: {CONTROL.light_err.get(i) or 'no reply yet'}")
            continue
        if sending and lv.get("fallback"):
            add("warn", f"fb-{i}", f"Intersection {i} board is running its own default timing (no valid command received)")
        ev, ev_age = lv.get("event") or "", lv.get("event_age")
        if ev and isinstance(ev_age, (int, float)) and 0 <= ev_age <= 120 and ev != "timing accepted":
            add("warn", f"ev-{i}-{ev}", f"Intersection {i} board: {ev} ({round(ev_age)} s ago)")
    return out


@app.route("/api/state")
def api_state():
    now = time.time()
    last = CONTROL.last
    cams = []
    for a in ENGINE.active_names():
        cam = ENGINE.cams[a]
        v = ENGINE.counts.get(a)
        light = None
        if last and cam.inter in last:
            i = last[cam.inter]
            light = {"own": i[cam.axis.lower()], "other": i["ew" if cam.axis == "NS" else "ns"],
                     "clearance": i["clearance"], "cycle": i["cycle"]}
        lv = CONTROL.live.get(cam.inter)
        live = None
        if lv and now - lv["t"] <= 4 and not lv["flash"]:
            ph = lv["phase"]
            live = {"phase": ph, "remaining": lv["remaining"], "own_green": ph == cam.axis + "_GREEN",
                    "other_green": ph == ("EW" if cam.axis == "NS" else "NS") + "_GREEN",
                    "own_running": lv[cam.axis.lower()], "other_running": lv["ew" if cam.axis == "NS" else "ns"]}
        cams.append({"name": a, "inter": cam.inter, "axis": cam.axis, "configured": bool(cam.url),
                     "online": cam.online, "fps": round(cam.fps, 1), "line": cam.line,
                     "vph": None if v is None else round(v[0], 1), "vph_age": None if v is None else round(now - v[1]),
                     "stale": a in (last["stale"] if last else []), "crossings": cam.crossings, "total": cam.total,
                     "light": light, "live": live})
    window = CFG["window_seconds"]
    return jsonify({
        "now": now, "demo": ENGINE.demo, "status": ENGINE.status, "network": TOPO.describe(),
        "window": window,
        "window_left": None if ENGINE.window_start is None else max(0, round(window - (now - ENGINE.window_start))),
        "cameras": cams,
        "control": {"model": CONTROL.model_info, "send": CFG["send_enabled"] and not ENGINE.demo,
                    "interval": CFG["control_interval"], "next_in": max(0, round(CONTROL.next_run - now)),
                    "last": last, "esp": CONTROL.esp, "max_stale": CFG["max_stale"],
                    "clearance": CONTROL.clearance(), "esp_urls": {"A": esp_url(CFG["esp_a"]), "B": esp_url(CFG["esp_b"])}},
        "alerts": build_alerts(now, cams, last),
        "log": [{"t": t, "m": m} for t, m in list(LOG)[-60:]],
    })

def tcp_open(host, port, timeout=2.0):
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def camera_host_port(value):
    v = (value or "").strip()
    if "://" in v:
        p = urlsplit(v)
        return p.hostname, (p.port or 554)
    return v, 554


def duplicate_cameras(cams):
    seen = {}
    for a, v in cams.items():
        host = (camera_host_port(v)[0] or "").lower()
        if host:
            seen.setdefault(host, []).append(a)
    return [(h, names) for h, names in seen.items() if len(names) > 1]


def esp_base(value):
    u = esp_url(value)
    return u[:-3] if u.endswith("/set") else u


def check_esp(value, flash=False):
    base = esp_base(value)
    if not base:
        return {"ok": False, "msg": "no IP entered"}
    try:
        r = requests.get(base, timeout=2.5)
    except requests.RequestException as e:
        return {"ok": False, "msg": f"unreachable ({type(e).__name__}). Check the IP shown in the board's serial "
                                    "monitor, and that this PC and the board are on the same Wi-Fi."}
    if r.status_code == 200 and "traffic controller" in r.text.lower():
        if not flash:
            return {"ok": True, "msg": "board is online (nothing was sent to the lights)"}
        try:
            f = requests.get(base.rstrip("/") + "/flash", params={"seconds": 3}, timeout=2.5)
        except requests.RequestException as e:
            return {"ok": False, "msg": f"board is online but the flash request failed ({type(e).__name__})"}
        if f.status_code == 200 and f.text.strip().upper().startswith("FLASH"):
            return {"ok": True, "msg": "board is online. Flashing the NS lights first (3 s), then the EW lights (3 s). Timing is unchanged."}
        return {"ok": True, "msg": "board is online, but it has no flash feature yet. Re-flash the updated Intersection2.ino to the board."}
    return {"ok": False, "msg": f"something answered (HTTP {r.status_code}) but it isn't the traffic-light firmware. Check the IP."}


def check_camera(name, value):
    value = (value or "").strip()
    if not value:
        return {"ok": False, "msg": "no IP entered"}
    if ENGINE.demo:
        return {"ok": True, "msg": "demo camera (simulated)"}
    cam = ENGINE.cams[name]
    saved = (CFG["cameras"].get(name) or "").strip()
    note = "" if value == saved else " (not saved yet: press Save & connect to use it)"
    if cam.online and value == saved:
        return {"ok": True, "msg": f"live, {cam.fps:.1f} fps"}
    host, port = camera_host_port(value)
    if not host or not tcp_open(host, port):
        return {"ok": False, "msg": f"can't reach {host}:{port}. Check the IP, that the camera is powered on, and that "
                                    "it is on the same network as this PC."}
    cap = cv2.VideoCapture(camera_url(CFG, value), cv2.CAP_FFMPEG, CAMERA_TIMEOUTS)
    try:
        if not cap.isOpened():
            return {"ok": False, "msg": "camera is reachable but refused the video stream. Check the camera username/"
                                        "password (Tapo: the 'Camera Account' in the Tapo app) and the stream path "
                                        "in Login & detection settings."}
        ok, frame = cap.read()
        if not ok or frame is None:
            return {"ok": False, "msg": "stream opened but no video frames arrived. Try the other stream path "
                                        "(/stream1 or /stream2)."}
        h, w = frame.shape[:2]
        return {"ok": True, "msg": f"video OK ({w}x{h}){note}"}
    finally:
        cap.release()


def _bad_value(*values):
    for v in values:
        if re.search(r"\s", v):
            return err(f"'{v}' contains a space: enter just the IP address, like 192.168.1.201")
    return None


@app.route("/api/test/camera", methods=["POST"])
def api_test_camera():
    b = request.get_json(silent=True) or {}
    name, value = b.get("name"), str(b.get("value", "")).strip()
    if not isinstance(name, str):
        return err("missing camera name")
    cam_or_404(name)
    bad = _bad_value(value)
    return bad if bad else jsonify(check_camera(name, value))


@app.route("/api/test/esp", methods=["POST"])
def api_test_esp():
    b = request.get_json(silent=True) or {}
    name, value = b.get("name"), str(b.get("value", "")).strip()
    if name not in ("A", "B"):
        return err("name must be A or B")
    bad = _bad_value(value)
    return bad if bad else jsonify(check_esp(value, flash=True))


@app.route("/api/selfcheck")
def api_selfcheck():
    items = []

    def add(label, status, detail=""):
        items.append({"label": label, "status": status, "detail": detail})

    pipe, st = ENGINE.pipeline, ENGINE.status
    if ENGINE.demo:
        add("Detector", "warn", "Demo mode: cameras are simulated, so nothing real is being tested")
    elif pipe is not None and pipe.ready:
        add("Detector", "ok", st)
    elif "error" in st.lower():
        add("Detector", "fail", st)
    else:
        add("Detector", "warn", st)

    cams = [ENGINE.cams[a] for a in ENGINE.active_names()]
    online = [c for c in cams if c.online]
    unconfigured = [c.name for c in cams if not c.url]
    offline = [c for c in cams if c.url and not c.online]

    def why(c):
        host, port = camera_host_port(CFG["cameras"].get(c.name, ""))
        if not host:
            return f"{c.name}: no IP"
        if not tcp_open(host, port, 1.5):
            return f"{c.name}: can't reach {host}:{port}"
        return f"{c.name}: reachable but no video (check camera login / stream path)"

    with ThreadPoolExecutor(max_workers=10) as ex:
        why_f = [ex.submit(why, c) for c in offline] if not ENGINE.demo else []
        esp_f = {i: ex.submit(check_esp, CFG[f"esp_{i.lower()}"]) for i in ENGINE.active} if not ENGINE.demo else {}
        reasons = [f.result() for f in why_f]
        esp_res = {i: f.result() for i, f in esp_f.items()}

    parts = []
    if offline:
        parts += reasons
    if unconfigured:
        parts.append("not configured: " + ", ".join(unconfigured))
    if len(online) == len(cams):
        add("Cameras", "ok", f"{len(online)}/{len(cams)} live")
    else:
        add("Cameras", "fail" if not online else "warn", f"{len(online)}/{len(cams)} live. " + "; ".join(parts))

    if online:
        no_line = [c.name for c in online if c.line is None]
        add("Stop lines", "warn" if no_line else "ok",
            ("not set (not counting): " + ", ".join(no_line)) if no_line else f"set on all {len(online)} live cameras")

    counts, stale = CONTROL.read_counts()
    if len(stale) > CFG["max_stale"]:
        add("Fresh counts", "warn",
            f"{len(stale)} approaches have no fresh count yet, so the controller sends DEFAULT timing "
            f"(limit is {CFG['max_stale']}). The first count appears after one window ({CFG['window_seconds']} s).")
    else:
        n_use = len(ENGINE.active_names())
        add("Fresh counts", "ok", f"{n_use - len(stale)}/{n_use} approaches have a recent count")

    if ENGINE.demo:
        add("ESP32 boards", "warn", "Demo mode: boards are never contacted")
    else:
        for i in ENGINE.active:
            r = esp_res[i]
            add(f"ESP32 {i}", "ok" if r["ok"] else "fail", r["msg"])

    mi = CONTROL.model_info
    add("Model", "ok", f"{mi['name']} ({'rule-based policy, raw car counts' if mi['max_count'] is None else 'trained up to %s veh/hr per approach' % mi['max_count']})")
    clr = CONTROL.clearance()
    diffs = [f"{i}: model assumed {mi['clearance_' + i]:g} s, controller uses {clr[i]:g} s"
             for i in ENGINE.active if abs(clr[i] - mi["clearance_" + i]) > 0.5]
    if diffs:
        add("Clearance", "info", "; ".join(diffs) + ". 12 s matches the firmware (4 s yellow + 2 s all-red, twice per cycle); "
            "the model's predicted waits just aren't exact for the real lights.")

    rank = {"ok": 0, "info": 0, "warn": 1, "fail": 2}
    worst = max((rank[x["status"]] for x in items), default=0)
    return jsonify({"items": items, "overall": ["ok", "warn", "fail"][worst], "demo": ENGINE.demo})


def main():
    global ENGINE, CONTROL, CFG, CFG_PATH, ALLOWED_HOSTS, TOPO
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1", help="use 0.0.0.0 to open it to your LAN (no password!)")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--demo", action="store_true", help="simulated cameras, never sends to the lights")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--experiment", metavar="PLAN.json", help="run the automated baseline-vs-adaptive experiment described in this plan file")
    ap.add_argument("--resume", metavar="RUN_DIR", help="continue an interrupted experiment run")
    args = ap.parse_args()
    os.chdir(BASE)
    logging.getLogger("werkzeug").setLevel(logging.WARNING)

    demo_cfg_path = BASE / "gui_config_demo.json"
                                                                             
                                                                     
    CFG_PATH = (demo_cfg_path if demo_cfg_path.is_file() else BASE / "gui_config.json") if args.demo else BASE / "gui_config.json"
    CFG = {**DEFAULTS, **load_json(CFG_PATH, {})}
    CFG["cameras"] = {**DEFAULTS["cameras"], **CFG.get("cameras", {})}
    TOPO = Topology(path_for(args.demo))
    in_use = approaches_of(TOPO.active)
    log("Network: " + ("two intersections (A and B)" if TOPO.active == "AB" else f"one intersection ({TOPO.active}) is the whole network"))
    for host, names in duplicate_cameras({a: v for a, v in CFG["cameras"].items() if a in in_use}):
        log(f"WARNING: camera {host} is set for {', '.join(names)}; the same view would be counted twice. Fix it in Settings.")
    for a, v in CFG["cameras"].items():
        if a in in_use and not (v or "").strip():
            log(f"WARNING: no camera address for {a}; its count will always be treated as missing.")
    if os.environ.get("TRAFFIC_CAM_PASSWORD"):
        CFG["password"] = os.environ["TRAFFIC_CAM_PASSWORD"]
    if args.demo:
        CFG.update(window_seconds=30, control_interval=30, send_enabled=False)
    if args.host not in ("127.0.0.1", "localhost", "::1"):
        ALLOWED_HOSTS = None
        print("WARNING: reachable from your network, and there is no login. Anyone who can open this page "
              "can change what the traffic lights get sent.")

    ENGINE = Engine(CFG, args.demo, TOPO)
    try:
        CONTROL = Control(ENGINE, CFG)
    except ValueError as e:
        log(f"Saved model failed to load ({e}); falling back to model.json")
        CFG["model"] = "model.json"
        CONTROL = Control(ENGINE, CFG)
    ENGINE.start()

    import experiment
    experiment.attach(app, ENGINE, CONTROL, CFG, args)

    import belt_control
    app.register_blueprint(belt_control.init(demo=args.demo, monitor=True, topo=TOPO))

    url = f"http://{'127.0.0.1' if args.host == '0.0.0.0' else args.host}:{args.port}"
    print(f"\nGUI running at {url}   (Ctrl+C to stop)\n")
    if not args.no_browser:
        threading.Timer(1.5, lambda: webbrowser.open(url)).start()
    app.run(host=args.host, port=args.port, threaded=True, debug=False)


if __name__ == "__main__":
    main()
