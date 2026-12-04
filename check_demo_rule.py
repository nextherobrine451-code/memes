# Author: Adam Oubtrou
import sys
sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
from controller import load_controller, green_seconds
from orchestrator import green_to_ns_ew
from traffic_features import APPROACHES
W, CLR, YF, YEL = 97, 12, 0.4, 4

def greens(ctl, cmd, I):
    g1, g2 = green_seconds(cmd[f"cycle_{I}"], cmd[f"green1_frac_{I}"], CLR)
    return green_to_ns_ew(g1, g2, ctl.cfg["phase1_axis"][I])             

def run(path, rates, n):
    ctl = load_controller(path); ctl.reset() if hasattr(ctl, "reset") else None
    cur = {"A": (33, 33), "B": (42, 43)} if "anchored" not in path else {"A": (38, 28), "B": (35, 50)}
    hist = []
    for k in range(n):
        r = rates(k) if callable(rates) else rates
        counts = {}
        for a in APPROACHES:
            ax, I = a[:2], a[3]
            g = cur[I][0 if ax == "NS" else 1]; C = sum(cur[I]) + CLR
            counts[a] = r[(I, ax)] / 120 * (g + YF * YEL) / C * W                                     
        cmd = ctl.choose(counts, window_s=W, current=None)
        cur = {I: greens(ctl, cmd, I) for I in "AB"}
        hist.append(dict(cur))
    return hist

def steady_check(path):
    bad, tot = [], 0
    for I in "AB":
        for ns in range(2, 26, 2):
            for ew in range(2, 26, 2):
                h = run(path, {("A","NS"):ns,("A","EW"):ew,("B","NS"):ns,("B","EW"):ew}, 8)[-1][I]
                tot += 1
                if ns - ew >= 4 and not h[0] > h[1]: bad.append((I, ns, ew, h))
                if ew - ns >= 4 and not h[1] > h[0]: bad.append((I, ns, ew, h))
    return bad, tot

def step_check(path):
    out = []
    for I in "AB":
        for base, up in ((8, 16), (8, 22), (14, 22)):
            for ax in ("NS", "EW"):
                def r(k, ax=ax):
                    d = {(i, a): base for i in "AB" for a in ("NS", "EW")}
                    if k >= 6: d[(I, ax)] = up
                    return d
                h = run(path, r, 14)
                i = 0 if ax == "NS" else 1
                before = h[5][I][i]; after = [h[k][I][i] for k in range(6, 14)]
                react = next((k - 5 for k, g in enumerate(h[6:], 6) if h[k][I][i] > before), None)
                out.append((I, ax, base, up, before, max(after), after[-1], react))
    return out

if __name__ == "__main__":
    for p in sys.argv[1:]:
        bad, tot = steady_check(p)
        print(f"\n== {p}: steady cases where busier lane (>=4 cars/2min more) did NOT get more green: {len(bad)}/{tot}")
        for b in bad[:6]: print("   ", b)
        st = step_check(p)
        noreact = [s for s in st if s[-1] is None]
        print(f"   step increases with no rise in that lane's green: {len(noreact)}/{len(st)}")
        for s in st[:12]: print("    I=%s %s %2d->%2d  green before %3d, max after %3d, final %3d, first rise after %s cycles" % s)
