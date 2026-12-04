# Author: Adam Oubtrou
import csv, json, sys, tempfile
from collections import defaultdict
from pathlib import Path
import numpy as np

BOOT = 4000


def load(run_dir):
    run_dir = Path(run_dir)
    events = []
    for line in (run_dir / "events.jsonl").read_text().splitlines():
        try:
            events.append(json.loads(line))
        except ValueError:
            pass
    blocks = json.loads((run_dir / "blocks.json").read_text()) if (run_dir / "blocks.json").exists() else []
    return events, blocks


def build_timelines(events):
    tl = defaultdict(list)
    for e in events:
        if e["k"] == "phase":
            tl[e["i"]].append((e["t"], "FLASH" if e.get("flash") else (e.get("phase") or "UNKNOWN")))
        elif e["k"] == "light_lost":
            tl[e["i"]].append((e["t"], "UNKNOWN"))
    for i in tl:
        tl[i].sort()
    return tl


def red_seconds(timeline, axis, t0, t1):
    if t1 <= t0 or not timeline:
        return 0.0, 0.0
    red = unknown = 0.0
    times = [x[0] for x in timeline]
    for k, (ts, st) in enumerate(timeline):
        te = times[k + 1] if k + 1 < len(timeline) else max(t1, ts)
        a, b = max(ts, t0), min(te, t1)
        if b <= a:
            continue
        if st in ("UNKNOWN", "FLASH"):
            unknown += b - a
        elif st not in (f"{axis}_GREEN", f"{axis}_YELLOW"):
            red += b - a
    if timeline[0][0] > t0:
        unknown += min(timeline[0][0], t1) - t0
    return red, unknown


def build_cars(events, blocks, tl):
    arrivals = defaultdict(list)
    for e in events:
        if e["k"] == "arrive":
            arrivals[(e["a"], e["id"])].append((e["t"], e.get("d")))
    cars, lost = [], []
    for e in events:
        if e["k"] == "cross" and e.get("first") is not None:
            a = e["a"]
            red, unk = red_seconds(tl.get(a[3], []), a[:2], e["first"], e["t"])
            d = next((dd for tt, dd in reversed(arrivals.get((a, e["id"]), [])) if tt <= e["t"] + 1e-6), None)
            cars.append({"approach": a, "inter": a[3], "axis": a[:2], "first": e["first"], "cross": e["t"],
                         "in_view_s": e["t"] - e["first"], "wait_s": red, "unknown_s": unk, "d_first": d})
        elif e["k"] == "lost":
            lost.append(e)
    for c in cars:
        c["block"] = c["mode"] = c["scenario"] = c["pair"] = None
        for b in blocks:
            if b.get("valid") and b["start"] + b["warmup_s"] <= c["first"] <= b["end"]:
                c["block"], c["mode"], c["scenario"], c["pair"] = b["id"], b["mode"], b["scenario"], b["pair"]
                break
    return cars, lost


def pooled(cars_by_mode):
    out = {}
    for m, cs in cars_by_mode.items():
        n = len(cs)
        out[m] = (sum(c["wait_s"] for c in cs) / n) if n else float("nan")
    return out


def compare(pairs, rng):
    def stat(sel):
        base = [c for i in sel for c in pairs[i]["baseline"]]
        adap = [c for i in sel for c in pairs[i]["adaptive"]]
        if not base or not adap:
            return None
        mb = np.mean([c["wait_s"] for c in base]); ma = np.mean([c["wait_s"] for c in adap])
        return mb, ma, mb - ma, (100 * (mb - ma) / mb if mb > 0 else float("nan"))
    idx = list(range(len(pairs)))
    point = stat(idx)
    if point is None:
        return None
    res = {"base": point[0], "adap": point[1], "red_s": point[2], "red_pct": point[3], "n_pairs": len(pairs),
           "n_base": sum(len(p["baseline"]) for p in pairs), "n_adap": sum(len(p["adaptive"]) for p in pairs), "ci_s": None, "ci_pct": None}
    if len(pairs) >= 3:
        boots = [stat(list(rng.integers(0, len(pairs), len(pairs)))) for _ in range(BOOT)]
        boots = np.array([b for b in boots if b is not None])
        if len(boots):
            res["ci_s"] = (float(np.percentile(boots[:, 2], 2.5)), float(np.percentile(boots[:, 2], 97.5)))
            res["ci_pct"] = (float(np.nanpercentile(boots[:, 3], 2.5)), float(np.nanpercentile(boots[:, 3], 97.5)))
    return res


def fmt_ci(ci, unit):
    return "n/a (need 3+ pairs)" if ci is None else f"{ci[0]:+.1f} to {ci[1]:+.1f}{unit}"


def window_stats(events, blocks):
    meta = next((e for e in events if e["k"] == "meta"), {})
    W = float((meta.get("config") or {}).get("window_seconds", 97))
    thr = 4 * W / 120
    out = defaultdict(lambda: {"swing": [], "order_ok": 0, "order_n": 0, "windows": 0, "fallback": 0})
    wins = [e for e in events if e["k"] == "window" and e.get("block")]
    by_block = defaultdict(list)
    for e in wins:
        by_block[e["block"]].append(e)
    for b in blocks:
        if not b.get("valid"):
            continue
        rows = [e for e in by_block.get(b["id"], []) if e["mode"] in ("adaptive", "baseline") and e["t"] >= b["start"] + b["warmup_s"]]
        o = out[b["mode"]]
        prev = None
        for e in rows:
            o["windows"] += 1
            o["fallback"] += bool(e.get("fb"))
            if prev is not None:
                shared = [i for i in "AB" if i in e["plan"] and i in prev["plan"]]
                if shared:
                    o["swing"].append(np.mean([abs(e["plan"][i][0] - prev["plan"][i][0]) + abs(e["plan"][i][1] - prev["plan"][i][1]) for i in shared]))
            prev = e
            for i in (k for k in "AB" if k in e["plan"]):
                ns = sum(v for a, v in e["counts"].items() if a[3] == i and a[:2] == "NS")
                ew = sum(v for a, v in e["counts"].items() if a[3] == i and a[:2] == "EW")
                if abs(ns - ew) >= thr and e["plan"][i][0] != e["plan"][i][1]:
                    o["order_n"] += 1
                    o["order_ok"] += (ns > ew) == (e["plan"][i][0] > e["plan"][i][1])
    return out


def analyse(run_dir, out_dir=None):
    run_dir = Path(run_dir); out_dir = Path(out_dir or run_dir)
    events, blocks = load(run_dir)
    tl = build_timelines(events)
    cars, lost = build_cars(events, blocks, tl)
    used = [c for c in cars if c["block"]]
    rng = np.random.default_rng(12345)

    with open(out_dir / "cars.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["block", "scenario", "mode", "pair", "approach", "first_seen", "crossed", "in_view_s", "red_wait_s", "unknown_light_s"])
        for c in used:
            w.writerow([c["block"], c["scenario"], c["mode"], c["pair"], c["approach"], f"{c['first']:.3f}", f"{c['cross']:.3f}",
                        f"{c['in_view_s']:.2f}", f"{c['wait_s']:.2f}", f"{c['unknown_s']:.2f}"])
    with open(out_dir / "blocks.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["block", "scenario", "pair", "mode", "valid", "reasons", "cars", "mean_wait_s"])
        for b in blocks:
            cs = [c for c in used if c["block"] == b["id"]]
            w.writerow([b["id"], b["scenario"], b["pair"], b["mode"], b["valid"], ";".join(b.get("reasons", [])), len(cs),
                        f"{np.mean([c['wait_s'] for c in cs]):.2f}" if cs else ""])

    scenarios = sorted({b["scenario"] for b in blocks if b.get("valid")})
    results, plot_rows = {}, []
    for sc in scenarios:
        pairs = []
        for p in sorted({b["pair"] for b in blocks if b["scenario"] == sc and b.get("valid")}):
            got = {}
            for b in blocks:
                if b["scenario"] == sc and b["pair"] == p and b.get("valid"):
                    got[b["mode"]] = [c for c in used if c["block"] == b["id"]]
            if "baseline" in got and "adaptive" in got and got["baseline"] and got["adaptive"]:
                pairs.append(got)
        results[sc] = compare(pairs, rng) if pairs else None
    overall = None
    ok = [sc for sc in scenarios if results[sc]]
    if ok:
        pct = np.mean([results[sc]["red_pct"] for sc in ok]); sec = np.mean([results[sc]["red_s"] for sc in ok])
        boots = []
        if all(results[sc]["n_pairs"] >= 3 for sc in ok):
            sc_pairs = {}
            for sc in ok:
                sc_pairs[sc] = []
                for p in sorted({b["pair"] for b in blocks if b["scenario"] == sc and b.get("valid")}):
                    got = {b["mode"]: [c for c in used if c["block"] == b["id"]] for b in blocks if b["scenario"] == sc and b["pair"] == p and b.get("valid")}
                    if got.get("baseline") and got.get("adaptive"):
                        sc_pairs[sc].append(got)
            for _ in range(2000):
                ds, ps = [], []
                for sc in ok:
                    pr = sc_pairs[sc]; samp = [pr[i] for i in rng.integers(0, len(pr), len(pr))]
                    r = compare(samp, rng) if False else None
                    mb = np.mean([c["wait_s"] for q in samp for c in q["baseline"]]); ma = np.mean([c["wait_s"] for q in samp for c in q["adaptive"]])
                    ds.append(mb - ma); ps.append(100 * (mb - ma) / mb if mb > 0 else np.nan)
                boots.append((np.mean(ds), np.nanmean(ps)))
        b = np.array(boots) if boots else None
        overall = {"red_s": sec, "red_pct": pct,
                   "ci_s": None if b is None else (float(np.percentile(b[:, 0], 2.5)), float(np.percentile(b[:, 0], 97.5))),
                   "ci_pct": None if b is None else (float(np.percentile(b[:, 1], 2.5)), float(np.percentile(b[:, 1], 97.5)))}

    guard = {}
    for sc in scenarios:
        for m in ("baseline", "adaptive"):
            cs = [c for c in used if c["scenario"] == sc and c["mode"] == m]
            if not cs:
                continue
            by_app = defaultdict(list)
            for c in cs:
                by_app[c["approach"]].append(c["wait_s"])
            worst = max(by_app.items(), key=lambda kv: np.mean(kv[1]))
            w = [c["wait_s"] for c in cs]
            guard[(sc, m)] = {"worst_app": worst[0], "worst_mean": float(np.mean(worst[1])), "p90": float(np.percentile(w, 90)), "max": float(max(w)), "n": len(cs)}
    wstats = window_stats(events, blocks)

    unk = sum(1 for c in used if c["unknown_s"] > 0.5)
    ds = defaultdict(list)
    for c in used:
        if c["d_first"] is not None:
            ds[c["approach"]].append(c["d_first"])
    sus = tot = 0
    for a, v in ds.items():
        med = np.median(v)
        sus += sum(1 for x in v if x < 0.3 * med); tot += len(v)
    lost_in = [e for e in lost if any(b.get("valid") and b["start"] + b["warmup_s"] <= e["first"] <= b["end"] for b in blocks)]
    invalid = [b for b in blocks if not b.get("valid")]

    L = []
    meta = next((e for e in events if e["k"] == "meta"), {})
    L.append(f"# Adaptive vs baseline: {meta.get('plan', {}).get('name', run_dir.name)}\n")
    L.append("Question: does the adaptive controller reduce the average wait per car across the network compared with the fixed baseline plan?\n")
    net = meta.get("network")
    if net:
        L.append("**Network measured:** " + ("both intersections (A and B)" if len(net) > 1 else f"intersection {net} only (one-intersection mode)") + ".\n")
    L.append("**Wait** = seconds a car spent facing a red or all-red light between its first sighting and its crossing of the stop line (yellow does not count). "
             "Each row compares paired adaptive and baseline blocks with the same traffic pattern. A positive reduction means adaptive waited less. "
             "Intervals are 95% bootstrap intervals over block pairs.\n")
    L.append("## Result\n")
    L.append("| Scenario | Baseline wait (s/car) | Adaptive wait (s/car) | Reduction (s) | 95% interval (s) | Reduction (%) | 95% interval (%) | Pairs | Cars (base / adaptive) |")
    L.append("|---|---|---|---|---|---|---|---|---|")
    for sc in scenarios:
        r = results[sc]
        if not r:
            L.append(f"| {sc} | no complete valid pair | | | | | | 0 | |"); continue
        L.append(f"| {sc} | {r['base']:.2f} | {r['adap']:.2f} | {r['red_s']:+.2f} | {fmt_ci(r['ci_s'], '')} | {r['red_pct']:+.1f}% | {fmt_ci(r['ci_pct'], '%')} | {r['n_pairs']} | {r['n_base']} / {r['n_adap']} |")
    if overall:
        L.append(f"| **All scenarios (equal weight)** | | | {overall['red_s']:+.2f} | {fmt_ci(overall['ci_s'], '')} | {overall['red_pct']:+.1f}% | {fmt_ci(overall['ci_pct'], '%')} | | |")
    L.append("\nThe overall row depends on the scenario mix chosen in the plan; the per-scenario rows are the main result.\n")
    L.append("## Guardrails (is any lane or car being sacrificed?)\n")
    L.append("| Scenario | Mode | Worst approach | Its mean wait (s) | 90th percentile (s) | Longest wait (s) | Cars |")
    L.append("|---|---|---|---|---|---|---|")
    for (sc, m), g in sorted(guard.items()):
        L.append(f"| {sc} | {m} | {g['worst_app']} | {g['worst_mean']:.1f} | {g['p90']:.1f} | {g['max']:.1f} | {g['n']} |")
    L.append("\n## Controller behaviour\n")
    for m in ("baseline", "adaptive"):
        o = wstats.get(m)
        if not o:
            continue
        sw = f"{np.mean(o['swing']):.1f} s" if o["swing"] else "n/a"
        order = f"{100 * o['order_ok'] / o['order_n']:.0f}% ({o['order_n']} windows)" if o["order_n"] else "n/a"
        L.append(f"- **{m}**: windows measured {o['windows']}; average change in green per window {sw}; busier direction got more green in {order}; windows on fallback timing {o['fallback']}.")
    L.append("\n## Data quality (read before trusting the numbers)\n")
    L.append(f"- Valid blocks: {sum(1 for b in blocks if b.get('valid'))}; invalid blocks: {len(invalid)}" + ("".join(f"\n  - {b['id']}: {', '.join(b.get('reasons') or ['unknown'])}" for b in invalid)))
    L.append(f"- Cars measured: {len(used)}. Tracks lost without crossing during measured periods: {len(lost_in)} ({100 * len(lost_in) / max(1, len(lost_in) + len(used)):.1f}% of tracked cars).")
    L.append(f"- Cars first seen unusually close to the stop line (possible tracker ID switches, which understate wait): {sus} of {tot} ({100 * sus / max(1, tot):.1f}%).")
    L.append(f"- Cars with light state unknown for part of their wait (board not answering): {unk}.")
    L.append("- Wait is measured from camera detections and the light phases read once a second, so each red edge can be off by about a second. Both modes are affected the same way.")
    L.append("- Cars still waiting when a block's drain period ended are not in the averages.")
    L.append("\nFiles: `cars.csv` (one row per car), `blocks.csv`, `events.jsonl` (raw log), `plan.json`, `schedule.json`.\n")
    (out_dir / "report.md").write_text("\n".join(L))

    try:
        import matplotlib; matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        rows = [(sc, results[sc]) for sc in scenarios if results[sc]]
        if rows:
            fig, ax = plt.subplots(figsize=(1.9 * len(rows) + 2, 4))
            x = np.arange(len(rows)); wd = 0.36
            ax.bar(x - wd / 2, [r["base"] for _, r in rows], wd, label="Baseline", color="#8a949c")
            ax.bar(x + wd / 2, [r["adap"] for _, r in rows], wd, label="Adaptive", color="#2b5bd7")
            for k, (_, r) in enumerate(rows):
                ax.text(k, max(r["base"], r["adap"]) * 1.03, f"{r['red_pct']:+.0f}%", ha="center", fontsize=10)
            ax.set_xticks(x); ax.set_xticklabels([sc for sc, _ in rows]); ax.set_ylabel("Average wait at red (s per car)")
            ax.legend(frameon=False); ax.spines[["top", "right"]].set_visible(False)
            fig.tight_layout(); fig.savefig(out_dir / "wait_by_scenario.png", dpi=150); plt.close(fig)
    except Exception as e:
        print(f"WARNING: plot not written ({type(e).__name__}: {e})", file=sys.stderr)
    try:
        plot_over_time(cars, blocks, scenarios, out_dir / "wait_over_time.png")
    except Exception as e:
        print(f"WARNING: time plot not written ({type(e).__name__}: {e})", file=sys.stderr)
    return out_dir / "report.md"


def plot_over_time(cars, blocks, scenarios, path, step_s=10):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    vb = [b for b in blocks if b.get("valid")]
    scs = [sc for sc in scenarios if any(b["scenario"] == sc for b in vb)]
    if not scs:
        return
    fig, axes = plt.subplots(1, len(scs), figsize=(5.2 * len(scs) + 1, 4.4), sharey=True, squeeze=False)
    colors = {"baseline": "#7b858d", "adaptive": "#2b5bd7"}
    for ax, sc in zip(axes[0], scs):
        sb = [b for b in vb if b["scenario"] == sc]
        length = max(b["end"] - b["start"] - b["warmup_s"] for b in sb)
        grid = np.arange(step_s, length + step_s, step_s)
        for mode in ("baseline", "adaptive"):
            rows = []
            for b in sb:
                if b["mode"] != mode:
                    continue
                t0 = b["start"] + b["warmup_s"]
                xs = np.sort([c["cross"] - t0 for c in cars if c["block"] == b["id"]])
                w = [c["wait_s"] for c in sorted((c for c in cars if c["block"] == b["id"]), key=lambda c: c["cross"])]
                cum = np.cumsum(w) / np.arange(1, len(w) + 1) if w else np.array([])
                row = np.full(len(grid), np.nan)
                for k, g in enumerate(grid):
                    m = np.searchsorted(xs, g, side="right")
                    if m >= 8 and g <= b["end"] - t0:
                        row[k] = cum[m - 1]
                rows.append(row)
            if not rows:
                continue
            M = np.array(rows); n = np.sum(~np.isnan(M), axis=0)
            import warnings
            with warnings.catch_warnings(), np.errstate(all="ignore"):
                warnings.simplefilter("ignore")
                mu = np.nanmean(M, axis=0); sd = np.nanstd(M, axis=0, ddof=1)
            ok = n >= 2
            ax.fill_between(grid, np.where(ok, mu - sd, np.nan), np.where(ok, mu + sd, np.nan), color=colors[mode], alpha=0.15, lw=0)
            ax.plot(grid, mu, color=colors[mode], lw=2.2, label=f"{mode.capitalize()} ({len(rows)} blocks)")
            last = np.where(~np.isnan(mu))[0]
            if len(last):
                ax.annotate(f"{mu[last[-1]]:.1f} s", (grid[last[-1]], mu[last[-1]]), xytext=(5, 0), textcoords="offset points",
                            va="center", fontsize=9, color=colors[mode], fontweight="bold")
        ax.set_title(sc); ax.set_xlabel("Seconds since warmup ended"); ax.set_xlim(0, length * 1.12)
        ax.set_ylim(bottom=0); ax.grid(axis="y", alpha=0.25); ax.spines[["top", "right"]].set_visible(False)
    axes[0][0].set_ylabel("Running average wait at red (s per car)")
    h, _ = axes[0][-1].get_legend_handles_labels()
    h.append(Patch(facecolor="#888888", alpha=0.25, label="Band: \u00b11 std dev across blocks"))
    axes[0][-1].legend(handles=h, frameon=False, fontsize=8, loc="upper right")
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)


def selftest():
    d = Path(tempfile.mkdtemp()); T0 = 1000.0; CYC = 32
    seq = [("NS_GREEN", 10), ("NS_YELLOW", 4), ("ALL_RED", 2), ("EW_GREEN", 10), ("EW_YELLOW", 4), ("ALL_RED", 2)]
    ev = [{"k": "meta", "t": T0 - 1, "config": {"window_seconds": 97}}]
    t = T0
    for _ in range(14):
        for ph, dur in seq:
            ev.append({"k": "phase", "t": t, "i": "A", "phase": ph, "ns": 10, "ew": 10}); t += dur
    blocks = []
    base = [("NS_A_SB", 11, 33), ("NS_A_SB", 0, 5), ("NS_A_SB", 17, 33), ("EW_A_WB", 5, 17)]
    adap = [("NS_A_SB", 11, 20), ("NS_A_SB", 0, 5), ("NS_A_SB", 17, 22), ("EW_A_WB", 5, 10)]
    nid = 1
    for k in range(6):
        mode = ["adaptive", "baseline", "baseline", "adaptive", "adaptive", "baseline"][k]
        start = T0 + 64 * k; pair = k // 2 + 1
        blocks.append({"id": f"s-P{pair}-{mode}", "scenario": "s", "pair": pair, "mode": mode, "start": start, "warmup_s": 0.0,
                       "end": start + 60, "drain_end": start + 80, "valid": True, "reasons": []})
        for a, f, c in (adap if mode == "adaptive" else base):
            ev.append({"k": "arrive", "t": start + f, "a": a, "id": nid, "d": 500})
            ev.append({"k": "cross", "t": start + c, "a": a, "id": nid, "first": start + f}); nid += 1
    (d / "events.jsonl").write_text("\n".join(json.dumps(e) for e in ev))
    (d / "blocks.json").write_text(json.dumps(blocks))
    analyse(d)
    rows = list(csv.DictReader(open(d / "cars.csv")))
    waits = sorted({round(float(r["red_wait_s"]), 3) for r in rows if r["mode"] == "baseline"})
    assert waits == [0.0, 11.0, 15.0, 18.0], waits
    assert sorted({round(float(r["red_wait_s"]), 3) for r in rows if r["mode"] == "adaptive"}) == [0.0, 5.0, 6.0], "adaptive waits"
    rep = (d / "report.md").read_text()
    assert "| s | 11.00 | 4.00 | +7.00 |" in rep, rep
    assert "+63.6%" in rep, rep
    assert (d / "wait_by_scenario.png").stat().st_size > 1000, "plot not written"
    assert (d / "wait_over_time.png").stat().st_size > 1000, "time plot not written"
    print("selftest passed: baseline 11.00 s/car, adaptive 4.00 s/car, reduction 7.00 s (63.6%)")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--selftest":
        selftest()
    elif len(sys.argv) > 1:
        print("report written to", analyse(sys.argv[1]))
    else:
        print("usage: python analyze.py RUN_DIR   |   python analyze.py --selftest")
