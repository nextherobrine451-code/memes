# Author: Adam Oubtrou
import hashlib, json, random, threading, time
from datetime import datetime
from pathlib import Path

from flask import jsonify, abort
from expevents import EVENTS

BASE = Path(__file__).resolve().parent
TOLERANCE_S = 10
LOCK = BASE / "experiment.lock"
LOCK_FRESH_S = 30
ACTIVE_STATES = ("starting", "waiting", "preparing", "running", "draining", "analysing")


def experiment_running():
    r = RUNNER
    if r is not None and r.is_alive() and r.status.get("state") in ACTIVE_STATES:
        return True
    try:
        return time.time() - LOCK.stat().st_mtime < LOCK_FRESH_S
    except OSError:
        return False
DEFAULT_PLAN = {
    "name": "adaptive vs baseline",
    "seed": 1,
    "block_minutes": 8,
    "prep_s": 30,
    "drain_s": 90,
    "warmup_s": 220,
    "pairs": 5,
    "max_retries": 2,
    "require_all_cameras": True,
    "scenarios": [
        {"name": "matched", "note": "MATCHED demand (cars per 2 min per camera): A NS 14, A EW 10; B NS 10, B EW 14"},
        {"name": "flipped", "note": "FLIPPED demand (cars per 2 min per camera): A NS 8, A EW 18; B NS 18, B EW 8"},
        {"name": "ns_heavy", "note": "NS-HEAVY demand (cars per 2 min per camera): NS 20, EW 6 at both intersections"},
    ],
}


def sha(path):
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()[:12]
    except OSError:
        return None


def build_schedule(plan):
    rng = random.Random(plan.get("seed", 1))
    scenarios = list(plan["scenarios"])
    rng.shuffle(scenarios)
    blocks = []
    for si, sc in enumerate(scenarios, 1):
        pairs = int(sc.get("pairs", plan["pairs"]))
        firsts = ["adaptive", "baseline"] * (pairs // 2) + (["adaptive"] if pairs % 2 else [])
        rng.shuffle(firsts)
        for p, first in enumerate(firsts, 1):
            second = "baseline" if first == "adaptive" else "adaptive"
            for mode in (first, second):
                blocks.append({"id": f"{sc['name']}-P{p}-{mode}", "scenario": sc["name"], "pair": p, "mode": mode,
                               "note": sc.get("note", ""), "minutes": float(sc.get("block_minutes", plan["block_minutes"]))})
    return blocks


class Runner(threading.Thread):
    def __init__(self, engine, control, cfg, plan, run_dir, resume=False, app=None):
        super().__init__(daemon=True)
        self.app = app
        self.engine, self.control, self.cfg, self.plan = engine, control, cfg, plan
        self.run_dir, self.resume = Path(run_dir), resume
        self.stop_flag = threading.Event()
        self.lock = threading.Lock()
        self.status = {"state": "starting", "message": "", "run_dir": str(self.run_dir), "block": None, "done": 0,
                       "total": 0, "blocks": [], "problems": [], "report": None}
        self.blocks_done = []
        self.approaches = list(engine.cams)
        self._beat = 0.0

    def heartbeat(self):
        if time.time() - self._beat >= 5:
            self._beat = time.time()
            try:
                LOCK.touch()
            except OSError:
                pass

    def set(self, **kw):
        with self.lock:
            self.status.update(kw)
        self.heartbeat()

    def sleep(self, seconds):
        end = time.time() + seconds
        while time.time() < end and not self.stop_flag.is_set():
            self.heartbeat()
            time.sleep(min(0.5, max(0.0, end - time.time())))
        return not self.stop_flag.is_set()

    def monitored(self):
        in_use = self.engine.active_names()
        if self.plan.get("require_all_cameras", True):
            return list(in_use)
        return [a for a in in_use if self.engine.cams[a].url]

    def preflight(self):
        probs = []
        eng, ctl = self.engine, self.control
        pipe = eng.pipeline
        if pipe is None or not getattr(pipe, "ready", False):
            probs.append("detector is still loading")
        for a in self.monitored():
            c = eng.cams[a]
            if not c.url:
                probs.append(f"{a}: no camera address")
            elif not c.online:
                probs.append(f"{a}: no camera signal")
            elif c.line is None:
                probs.append(f"{a}: no stop line set")
        if not eng.demo:
            if not self.cfg.get("send_enabled"):
                probs.append("'Send to lights' is off (turn it on in Settings so the boards get the timings)")
            for i in ctl.active:
                lv = ctl.live.get(i)
                if lv is None or time.time() - lv["t"] > 4:
                    probs.append(f"board {i} is not answering ({ctl.light_err.get(i) or 'no reply yet'})")
        return probs

    def health(self, block_start, mode):
        probs = []
        for a in self.monitored():
            if not self.engine.cams[a].online:
                probs.append(f"camera {a} offline")
        if not self.engine.demo:
            now = time.time()
            for i in self.control.active:
                lv = self.control.live.get(i)
                if lv is None or now - lv["t"] > 4:
                    probs.append(f"board {i} not answering")
                elif lv.get("flash"):
                    probs.append(f"board {i} flashing")
                elif lv.get("fallback"):
                    probs.append(f"board {i} on its own default timing")
                e = self.control.esp.get(i)
                if e and e.get("sent") and e.get("ok") is False and e.get("t", 0) >= block_start:
                    probs.append(f"board {i} rejected the timing")
        last = self.control.last
        if mode == "adaptive" and last and last["t"] >= block_start and last["fallback"]:
            probs.append("controller fell back to default timing")
        return probs

    def save_blocks(self):
        (self.run_dir / "blocks.json").write_text(json.dumps(self.blocks_done, indent=1))

    def run(self):
        try:
            self.main()
        except Exception as e:
            self.set(state="error", message=f"{type(e).__name__}: {e}")
            raise
        finally:
            try:
                self.control.set_mode("adaptive")
            except Exception:
                pass
            EVENTS.close()
            try:
                LOCK.unlink()
            except OSError:
                pass

    def main(self):
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.heartbeat()
        net_path = self.run_dir / "network.json"
        now_net = self.control.active
        if self.resume and net_path.exists():
            try:
                was = json.loads(net_path.read_text()).get("active")
            except (OSError, ValueError):
                was = None
            if was and was != now_net:
                self.set(state="error", message=f"This run measured network '{was}' but the network is now '{now_net}'. "
                         "Set the network back (monitor, left panel, Network) and resume again; mixing networks would corrupt the results.")
                return
        elif not net_path.exists():
            net_path.write_text(json.dumps({"active": now_net}))
        sched_path = self.run_dir / "schedule.json"
        if self.resume and sched_path.exists():
            schedule = json.loads(sched_path.read_text())
            if (self.run_dir / "blocks.json").exists():
                self.blocks_done = json.loads((self.run_dir / "blocks.json").read_text())
        else:
            schedule = build_schedule(self.plan)
            sched_path.write_text(json.dumps(schedule, indent=1))
            (self.run_dir / "plan.json").write_text(json.dumps(self.plan, indent=1))
        valid_done = {b["id"] for b in self.blocks_done if b.get("valid")}
        queue = [b for b in schedule if b["id"] not in valid_done]
        retries = {}
        for b in self.blocks_done:
            if not b.get("valid"):
                retries[b["id"].split("-R")[0]] = retries.get(b["id"].split("-R")[0], 0) + 1
        self.set(total=len(schedule), done=len(valid_done))

        t_wait = time.time()
        while not self.stop_flag.is_set():
            probs = self.preflight()
            self.set(state="waiting", problems=probs, message="Waiting for: " + "; ".join(probs) if probs else "")
            if not probs:
                break
            if time.time() - t_wait > 30 * 60:
                self.set(state="error", message="Gave up waiting for: " + "; ".join(probs))
                return
            self.sleep(5)
        if self.stop_flag.is_set():
            self.set(state="stopped")
            return
        self.set(problems=[], message="")

        EVENTS.open(self.run_dir / "events.jsonl")
        cfg_safe = {k: v for k, v in self.cfg.items() if k != "password"}
        belts = {}
        try:
            belts = self.app.test_client().get("/api/belts/state").get_json(silent=True) or {}
        except Exception:
            pass
        EVENTS.emit("meta", resumed=bool(self.resume), plan=self.plan, config=cfg_safe, demo=self.engine.demo,
                    approaches=self.monitored(), network=self.control.active, model=self.control.model_info,
                    policy_json=(BASE / self.cfg["model"]).read_text() if (BASE / self.cfg["model"]).exists() else None,
                    files={f: sha(BASE / f) for f in ("gui_app.py", "policy.py", "controller.py", "experiment.py", self.cfg["model"])},
                    belts=belts, started=datetime.now().isoformat())

        while queue and not self.stop_flag.is_set():
            blk = queue.pop(0)
            rec = self.run_block(blk, len(valid_done) + 1)
            if rec is None:
                break
            self.blocks_done.append(rec)
            self.save_blocks()
            if rec["valid"]:
                valid_done.add(rec["id"])
            else:
                base_id = blk["id"].split("-R")[0]
                retries[base_id] = retries.get(base_id, 0) + 1
                if retries[base_id] <= int(self.plan.get("max_retries", 2)):
                    queue.append(dict(blk, id=f"{base_id}-R{retries[base_id]}"))
            self.set(done=len(valid_done), blocks=[{k: b[k] for k in ("id", "valid", "reasons")} for b in self.blocks_done])

        if self.stop_flag.is_set():
            self.set(state="stopped", message="Stopped. Resume with:  python gui_app.py --resume " + str(self.run_dir))
            return
        self.set(state="analysing", message="Writing the report...")
        EVENTS.emit("run_end")
        EVENTS.close()
        try:
            import analyze
            report = analyze.analyse(self.run_dir)
            self.set(state="done", message="Finished.", report=str(report))
        except Exception as e:
            self.set(state="done", message=f"Finished, but the analysis failed ({type(e).__name__}: {e}). Run: python analyze.py {self.run_dir}")

    def run_block(self, blk, n):
        plan = self.plan
        block_s = blk["minutes"] * 60
        warm = float(plan.get("warmup_s", 2.2 * self.cfg["window_seconds"]))
        drain = float(plan.get("drain_s", 90))
        label = {"block": blk["id"], "n": n, "mode": blk["mode"], "scenario": blk["scenario"]}
        prep = float(plan.get("prep_s", 30))
        t0 = time.time()
        while time.time() - t0 < prep and not self.stop_flag.is_set():
            self.set(state="preparing", block=label, message=f"LOAD NOW - {blk['note']}  (starting in {int(prep - (time.time() - t0))} s)")
            time.sleep(0.5)
        if self.stop_flag.is_set():
            return None
        self.control.set_mode(blk["mode"], blk["id"])
        start = time.time()
        EVENTS.emit("block_start", **label, t=round(start, 3), warmup_s=warm, minutes=blk["minutes"])
        bad = {}
        while time.time() - start < block_s and not self.stop_flag.is_set():
            el = time.time() - start
            for p in self.health(start, blk["mode"]):
                bad[p] = bad.get(p, 0) + 2
            self.set(state="running", block=dict(label, elapsed=int(el), length=int(block_s), warmup=el < warm),
                     message=f"{blk['mode'].upper()} block {n} of {self.status['total']} ({blk['scenario']}): {int(el)} s of {int(block_s)} s"
                             + ("  [warm-up, not measured]" if el < warm else ""))
            self.sleep(2)
        end = time.time()
        if self.stop_flag.is_set():
            EVENTS.emit("block_end", **label, t=round(end, 3), valid=False, reasons=["stopped"])
            return None
        reasons = sorted(p for p, s in bad.items() if s > TOLERANCE_S)
        EVENTS.emit("block_end", **label, t=round(end, 3), valid=not reasons, reasons=reasons)
        self.set(state="draining", message=f"Stop loading cars. Letting the queues clear ({int(drain)} s)...")
        self.sleep(drain)
        drain_end = time.time()
        EVENTS.emit("drain_end", **label, t=round(drain_end, 3))
        return {"id": blk["id"], "scenario": blk["scenario"], "pair": blk["pair"], "mode": blk["mode"],
                "start": start, "warmup_s": warm, "end": end, "drain_end": drain_end,
                "valid": not reasons, "reasons": reasons}


PAGE = """<!doctype html><meta charset=utf-8><title>Experiment</title><meta name=viewport content="width=device-width,initial-scale=1">
<style>body{font:18px system-ui;margin:2rem auto;max-width:46rem;padding:0 1rem;background:#f4f6f4;color:#161d22}h1{font-size:1.5rem}
.card{background:#fff;padding:1rem 1.2rem;border-left:.4rem solid #2b5bd7;margin:1rem 0}.big{font-size:1.4rem;font-weight:700}
.load{background:#fff3cd;border-color:#f2b705}.bad{border-color:#bd443d}.ok{border-color:#1a7f4b}small{color:#5b6670}
progress{width:100%;height:1.2rem}button{font-size:1rem;padding:.5rem 1rem}table{border-collapse:collapse;width:100%}td{padding:.2rem .4rem;border-bottom:1px solid #ddd}</style>
<h1>Automated experiment</h1><div id=c class=card>loading...</div><div id=b></div>
<p><button id=stop>Stop after saving progress</button></p><script>
const $=id=>document.getElementById(id);
async function poll(){try{const s=await (await fetch('/api/experiment')).json();const c=$('c');
 c.className='card '+(s.state==='preparing'?'load':s.state==='error'?'bad':s.state==='done'?'ok':'');
 c.innerHTML='<div class=big>'+s.state.toUpperCase()+'</div><div>'+(s.message||'')+'</div>'+
  (s.total?'<p><progress max='+s.total+' value='+s.done+'></progress><br><small>'+s.done+' of '+s.total+' blocks done</small></p>':'')+
  (s.report?'<p>Report: '+s.report+'</p>':'');
 $('b').innerHTML=s.blocks&&s.blocks.length?'<table>'+s.blocks.map(b=>'<tr><td>'+b.id+'</td><td>'+(b.valid?'ok':'invalid: '+b.reasons.join(', '))+'</td></tr>').join('')+'</table>':'';
}catch(e){}}
$('stop').onclick=()=>fetch('/api/experiment/stop',{method:'POST',headers:{'X-Requested-With':'traffic-gui'}});
poll();setInterval(poll,2000);</script>"""

RUNNER = None


def attach(app, engine, control, cfg, args):
    global RUNNER

    @app.route("/experiment")
    def experiment_page():
        return PAGE

    @app.route("/api/experiment")
    def experiment_status():
        if RUNNER is None:
            return jsonify({"state": "idle", "message": "No experiment running. Start one with --experiment PLAN.json", "blocks": []})
        with RUNNER.lock:
            return jsonify(RUNNER.status)

    @app.route("/api/experiment/stop", methods=["POST"])
    def experiment_stop():
        if RUNNER is None:
            abort(404)
        RUNNER.stop_flag.set()
        return jsonify({"ok": True})

    if args.experiment or args.resume:
        if args.resume:
            run_dir = Path(args.resume)
            if not run_dir.is_absolute():
                run_dir = BASE / run_dir
            plan = json.loads((run_dir / "plan.json").read_text())
        else:
            plan = {**DEFAULT_PLAN, **json.loads(Path(args.experiment).read_text())}
            run_dir = BASE / "runs" / (datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + "".join(c if c.isalnum() else "_" for c in plan["name"]))
        RUNNER = Runner(engine, control, cfg, plan, run_dir, resume=bool(args.resume), app=app)
        RUNNER.start()
