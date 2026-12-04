# Author: Adam Oubtrou
import numpy as np
import pandas as pd

APPROACHES = [
    "NS_A_SB", "NS_A_NB", "EW_A_WB", "EW_A_EB",
    "NS_B_SB", "NS_B_NB", "EW_B_WB", "EW_B_EB",
]
TIMING_COLS = ["cycle_A", "green1_frac_A", "cycle_B", "green1_frac_B"]

DEFAULT_CFG = {
    "phase1_axis": {"A": "NS", "B": "EW"},
    "clearance_s": {"A": 9.0, "B": 8.0},
    "sat_flow": 1800.0,
    "use_time": False,
}


def approaches_of(active="AB"):
    return [a for a in APPROACHES if a.split("_")[1] in active]


def phase_groups(inter, axis):
    ns = [f"NS_{inter}_SB", f"NS_{inter}_NB"]
    ew = [f"EW_{inter}_WB", f"EW_{inter}_EB"]
    return (ns, ew) if axis == "NS" else (ew, ns)


def build_features(df, cfg):
    f = {}
    for a in APPROACHES:
        f[f"count_{a}"] = df[f"count_{a}"].astype(float)
    f["total_demand"] = sum(f[f"count_{a}"] for a in APPROACHES)

    for I in "AB":
        C = df[f"cycle_{I}"].astype(float)
        g1 = df[f"green1_frac_{I}"].astype(float)
        avail = (1.0 - cfg["clearance_s"][I] / C).clip(lower=0.05)
        lam = {1: g1 * avail, 2: (1.0 - g1) * avail}
        groups = dict(zip((1, 2), phase_groups(I, cfg["phase1_axis"][I])))

        v, ud_num = {}, 0.0
        for k in (1, 2):
            a0, a1 = groups[k]
            v[k] = df[f"count_{a0}"].astype(float) + df[f"count_{a1}"].astype(float)
            busiest = np.maximum(df[f"count_{a0}"].astype(float), df[f"count_{a1}"].astype(float))
            x = busiest / (cfg["sat_flow"] * lam[k])
            f[f"x{k}_{I}"] = x.clip(upper=1.5)
            f[f"over{k}_{I}"] = (x - 0.8).clip(lower=0.0, upper=1.0)
            ud_num = ud_num + v[k] * C * (1.0 - lam[k]) ** 2 / 2.0

        vt = (v[1] + v[2]).clip(lower=1.0)
        f[f"ud_{I}"] = ud_num / vt
        f[f"imbg_{I}"] = (v[1] - v[2]) / vt * g1
        f[f"cycle_{I}"] = C
        f[f"g1_{I}"] = g1

    if cfg.get("use_time"):
        f["time_sin"] = df["time_sin"].astype(float)
        f["time_cos"] = df["time_cos"].astype(float)

    return pd.DataFrame(f, index=df.index)
