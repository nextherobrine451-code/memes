# Author: Adam Oubtrou
import argparse
import json
import math

import numpy as np
import pandas as pd

from traffic_features import APPROACHES, TIMING_COLS, build_features

DEFAULT_TIMING = {"cycle_A": 90.0, "green1_frac_A": 0.5, "cycle_B": 90.0, "green1_frac_B": 0.5}


def green_seconds(cycle, green1_frac, clearance_s):
    available = cycle - clearance_s
    if available <= 0:
        raise ValueError("cycle shorter than fixed clearance")
    g1 = int(round(available * green1_frac))
    g2 = int(round(available)) - g1
    return g1, g2


class TimingController:
    def __init__(self, model_path):
        with open(model_path) as fh:
            m = json.load(fh)
        self.m = m
        self.cfg = m["config"]
        self.names = m["feature_names"]
        self.mean = np.array(m["scaler_mean"])
        self.scale = np.array(m["scaler_scale"])
        self.coef = np.array(m["coef"])
        self.intercept = m["intercept"]
        self.limits = m["limits"]
        self.default = {c: float(np.clip(DEFAULT_TIMING[c], *self.limits[c])) for c in TIMING_COLS}

    def predict_wait(self, df):
        X = build_features(df, self.cfg)[self.names].values
        z = ((X - self.mean) / self.scale) @ self.coef + self.intercept
        return np.expm1(np.clip(z, 0, None))

    def _frame(self, counts, timings, time_slot):
        df = pd.DataFrame(timings, columns=TIMING_COLS)
        for a in APPROACHES:
            df[f"count_{a}"] = counts[a]
        if self.cfg.get("use_time"):
            if time_slot is None:
                raise ValueError("model was trained with time features; pass time_slot (0-95)")
            ang = 2 * math.pi * time_slot / 96
            df["time_sin"], df["time_cos"] = math.sin(ang), math.cos(ang)
        return df

    def _lhs(self, n, rng):
        u = np.empty((n, 4))
        for d in range(4):
            u[:, d] = (rng.permutation(n) + rng.random(n)) / n
        lo = np.array([self.limits[c][0] for c in TIMING_COLS])
        hi = np.array([self.limits[c][1] for c in TIMING_COLS])
        return lo + u * (hi - lo)

    def choose(self, counts, window_s=120.0, time_slot=None, n_candidates=4000, seed=0,
               current=None, min_gain=0.05, extrapolation_margin=1.15, stale=None, **_):
        counts_vph = {a: float(v) * 3600.0 / window_s for a, v in counts.items()}
        missing = [a for a in APPROACHES if a not in counts_vph]
        if missing:
            raise ValueError(f"missing counts for {missing}")
        counts = {a: max(0.0, float(counts_vph[a])) for a in APPROACHES}

        too_high = [a for a in APPROACHES
                    if counts[a] > extrapolation_margin * self.m["train_count_max"][a]]
        if too_high:
            out = dict(self.default)
            out.update(fallback=True, reason=f"counts above training range: {too_high}")
            return out

        rng = np.random.default_rng(seed)
        cand = self._lhs(n_candidates, rng)
        extra = [[self.default[c] for c in TIMING_COLS]]
        if current is not None:
            extra.append([float(np.clip(current[c], *self.limits[c])) for c in TIMING_COLS])
        cand = np.vstack([cand, extra])

        pred = self.predict_wait(self._frame(counts, cand, time_slot))
        best = int(np.argmin(pred))
        pick = cand[best]
        pred_pick = float(pred[best])
        if current is not None:
            pred_cur = float(pred[-1])
            if pred_cur <= pred_pick * (1 + min_gain):
                pick, pred_pick = cand[-1], pred_cur
        out = dict(zip(TIMING_COLS, (float(v) for v in pick)))
        out.update(fallback=False, pred_wait_s=pred_pick, pred_wait_default_s=float(pred[-2 if current is not None else -1]))
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--counts", nargs="+", required=True, help="APPROACH=veh_per_hr ...")
    ap.add_argument("--time-slot", type=int, default=None)
    args = ap.parse_args()
    counts = {k: float(v) for k, v in (p.split("=") for p in args.counts)}
    cmd = TimingController(args.model).choose(counts, time_slot=args.time_slot)
    print(json.dumps(cmd, indent=2))


if __name__ == "__main__":
    main()


def load_controller(path):
    with open(path) as fh:
        m = json.load(fh)
    if m.get("type") == "policy":
        from policy import PolicyController, CertifiedBeltPolicy
        return (CertifiedBeltPolicy if m.get("mode") == "certified" else PolicyController)(m.get("config"))
    return TimingController(path)
