# Author: Adam Oubtrou
import math
import numpy as np
from traffic_features import APPROACHES, phase_groups

DEFAULT_CFG = {"phase1_axis": {"A": "NS", "B": "EW"}, "clearance_s": {"A": 12.0, "B": 12.0},
               "discharge_rate": 0.5, "min_green": 10.0, "max_green": 90.0,
               "min_cycle": 40.0, "max_cycle": 120.0, "alpha": 0.7,
               "sat_trigger": 0.95, "startup_loss": 2.0, "belt_mode": False, "sat_boost": 1.2, "sat_ramp": 1.6, "use_time": False, "max_step_s": None}


def stale_at(inter, stale):
    return any(a.split("_")[1] == inter for a in (stale or ()))


class PolicyController:
    def __init__(self, cfg=None):
        self.cfg = dict(DEFAULT_CFG, **(cfg or {}))
        self.m = {"train_count_max": {a: 1e9 for a in APPROACHES}}
                                                                                      
                                                                                           
        startup = self.cfg.get("startup_green", {})
        self.default = {}
        for inter in "AB":
            greens = startup.get(inter, {})
            ns = float(greens.get("NS", 30.0))
            ew = float(greens.get("EW", 30.0))
            total_green = ns + ew
            self.default[f"cycle_{inter}"] = total_green + float(self.cfg["clearance_s"][inter])
            phase1 = self.cfg["phase1_axis"][inter]
            phase1_green = ns if phase1 == "NS" else ew
            self.default[f"green1_frac_{inter}"] = phase1_green / total_green if total_green else 0.5
        self.reset()

    def reset(self):
        self.est, self.prev, self.last_g, self.hold, self.k, self.bank = {}, {}, {}, {}, {}, {}

    def _intersection(self, I, counts, W, eff=None):
        c = self.cfg; s = c["discharge_rate"] * W; L = c["clearance_s"][I]
        g1, g2 = c["min_green"], c["max_green"]
        groups = phase_groups(I, c["phase1_axis"][I])
        if c.get("shield") and I in self.last_g:
            base = (sum(self.last_g[I]) / 2.0)
            adv = sum(counts[a] * (1 - base / max(self.last_g[I][k], 1.0)) for k, grp in enumerate(groups) for a in grp)
            self.bank[I] = self.bank.get(I, 0.0) + adv
            if abs(self.last_g[I][0] - self.last_g[I][1]) > 1:
                if adv < -c.get("shield_tol", 0.5):
                    self.k[I] = self.k.get(I, 0) + 1; self.hold[I] = 2 ** self.k[I] - 1
                elif adv > c.get("shield_tol", 0.5):
                    self.k[I] = max(self.k.get(I, 0) - 1, 0)
        y = []
        for k, grp in enumerate(groups):
            flows = []
            for a in grp:
                obs = counts[a]
                prev = self.est.get(a, obs)
                if c.get("belt_mode") and (I, k) in self.prev:
                                                                                                                               
                    share_run = (eff or {}).get((I, a.split("_")[0]))
                    obs = obs / max(share_run if share_run is not None else self.prev[(I, k)], 0.15)
                    self.est[a] = c["alpha"] * obs + (1 - c["alpha"]) * prev
                elif (I, k) in self.prev and obs >= c["sat_trigger"] * s * self.prev[(I, k)]:
                    obs = max(obs * c["sat_boost"], prev * c["sat_ramp"])
                    self.est[a] = obs
                else:
                    self.est[a] = c["alpha"] * obs + (1 - c["alpha"]) * prev
                flows.append(self.est[a])
            y.append((sum(flows) if c.get("belt_mode") else max(flows)) / s)
        Y = min(sum(y), 0.9)
        C = float(c["fixed_cycle"][I]) if c.get("fixed_cycle") else float(np.clip((1.5 * L + 5) / (1 - Y), c["min_cycle"], c["max_cycle"]))
        G = C - L
        lo, hi = c["min_green"], min(c["max_green"], G - c["min_green"])
        share = 0.5 if sum(y) < 1e-9 else y[0] / sum(y)
        if sum(y) > 1e-9 and c.get("sharpen", 1.0) != 1.0:
            a_, b_ = y[0] ** c["sharpen"], y[1] ** c["sharpen"]; share = a_ / (a_ + b_)
        if abs(share - 0.5) < c.get("deadband", 0.0): share = 0.5
        if self.hold.get(I, 0) > 0: share = 0.5; self.hold[I] -= 1
        ga = float(np.clip(round(G * share), lo, hi)); gb = round(G) - ga
        m = c.get("max_step_s")
        if m and I in self.last_g:                                                                                               
            ga = float(np.clip(ga, self.last_g[I][0] - m, self.last_g[I][0] + m)); gb = round(G) - ga
        # Hard rule: the axis with more demand per green second never gets less green than the other.
        # The step limit and the 0.5 overrides above can break this; a tie is allowed.
        Gr = round(G)
        tot_y = y[0] + y[1]
        gap = abs(y[0] - y[1]) / tot_y if tot_y > 1e-9 else 0.0     # relative demand gap, 0..1
        if c.get("enforce_order", True) and gap > c.get("order_margin", 0.0) + 1e-9:
            if y[0] > y[1] and ga < gb:
                ga = float(min(hi, math.ceil(Gr / 2))); gb = Gr - ga
            elif y[1] > y[0] and gb < ga:
                ga = float(max(lo, math.floor(Gr / 2))); gb = Gr - ga
        self.last_g[I] = (ga, gb)
        for k, g in enumerate((ga, gb)):
            self.prev[(I, k)] = (max(g - c["startup_loss"], 0) + c.get("yellow_speed_frac", 0.0) * c.get("yellow_s", 4.0)) / (ga + gb + L)
        return {f"cycle_{I}": ga + gb + L, f"green1_frac_{I}": ga / (ga + gb), f"demand_{I}": (float(y[0]), float(y[1]))}, (ga, gb)

    def choose(self, counts, window_s=120.0, time_slot=None, current=None, stale=(), eff=None, active="AB", **_):
        out = {"fallback": False}
        for I in "AB":
            if I not in active:
                out[f"cycle_{I}"], out[f"green1_frac_{I}"] = self.default[f"cycle_{I}"], self.default[f"green1_frac_{I}"]
                continue
            if stale_at(I, stale):
                                                                                                                  
                if I in self.last_g:
                    ga, gb = self.last_g[I]; out[f"cycle_{I}"] = ga + gb + self.cfg["clearance_s"][I]
                    out[f"green1_frac_{I}"] = ga / (ga + gb)
                else:
                    out[f"cycle_{I}"], out[f"green1_frac_{I}"] = self.default[f"cycle_{I}"], self.default[f"green1_frac_{I}"]
                continue
            o, _g = self._intersection(I, {a: max(0.0, float(counts[a])) for a in APPROACHES}, float(window_s), eff)
            out.update(o)
        return out


class CertifiedBeltPolicy(PolicyController):
    def __init__(self, cfg=None):
        super().__init__(dict({"baseline_green": {"A": {"NS": 38, "EW": 28}, "B": {"NS": 35, "EW": 50}},
                               "margin": 4, "tilt_cycles": 2, "sharpen": 2.0,
                               "min_tilt_green": 12.0, "abort_tol": 0.5}, **(cfg or {})))
        self.reset()

    def reset(self):
        super().reset(); self.st = {}

    def base(self, I):
        bg = self.cfg["baseline_green"][I]; ax1 = self.cfg["phase1_axis"][I]
        return float(bg[ax1]), float(bg["EW" if ax1 == "NS" else "NS"])

    def _step(self, I, counts, W):
        c = self.cfg; L = c["clearance_s"][I]
        g0 = self.base(I); G = sum(g0); C = G + L; scale = W / C
        groups = phase_groups(I, c["phase1_axis"][I])
        n = [sum(counts[a] for a in grp) for grp in groups]
        s = self.st.setdefault(I, {"mode": "base", "evens": 2, "left": 0, "skip": False, "g": g0})
        if s["mode"] == "base":
            if s["evens"] < 2:
                s["evens"] += 1; return g0
            hi = 0 if n[0] / g0[0] >= n[1] / g0[1] else 1; lo = 1 - hi
            if n[hi] - n[lo] * g0[hi] / g0[lo] >= c["margin"]:
                r = [n[0] / g0[0], n[1] / g0[1]]; p = c["sharpen"]
                share = max(r[hi] ** p / (r[hi] ** p + r[lo] ** p), g0[hi] / G)
                g_hi = float(np.clip(round(G * share), g0[hi], G - c["min_tilt_green"]))
                if g_hi > g0[hi]:
                    g = [0, 0]; g[hi] = g_hi; g[lo] = G - g_hi
                    s.update(mode="tilt", left=c["tilt_cycles"], skip=True, g=tuple(g)); return s["g"]
            return g0
        if not s["skip"]:
            adv = sum(n[k] * (1 - g0[k] / s["g"][k]) for k in (0, 1))
            if adv < -c["abort_tol"] * max(scale, 1.0):
                s.update(mode="base", evens=1); return g0
        s["skip"] = False; s["left"] -= 1
        if s["left"] <= 0:
            s.update(mode="base", evens=1); return g0
        return s["g"]

    def choose(self, counts, window_s=72.0, time_slot=None, current=None, stale=(), active="AB", **_):
        out = {"fallback": False}
        for I in "AB":
            if I not in active:
                ga, gb = self.base(I); self.st.pop(I, None)
            elif stale_at(I, stale):
                ga, gb = self.base(I); self.st.pop(I, None)                                                          
            else:
                ga, gb = self._step(I, {a: max(0.0, float(counts[a])) for a in APPROACHES}, float(window_s))
            L = self.cfg["clearance_s"][I]
            out[f"cycle_{I}"] = ga + gb + L; out[f"green1_frac_{I}"] = ga / (ga + gb)
        return out
