# Author: Adam Oubtrou
import itertools, numpy as np, simulate as S
from policy import PolicyController
fixed = {n: np.mean([S.run(None, d, 40, 100+s, adaptive=False) for s in range(6)]) for n, d in S.SC.items()}
best = []
for trig, ramp, boost, alpha in itertools.product([0.85, 0.9, 0.95], [1.3, 1.6, 2.0], [1.2, 1.4], [0.5, 0.7]):
    p = PolicyController({"sat_trigger": trig, "sat_ramp": ramp, "sat_boost": boost, "alpha": alpha})
    gains = []
    for n, d in S.SC.items():
        w = []
        for s in range(6): p.reset(); w.append(S.run(p, d, 40, 100+s))
        gains.append(1 - np.mean(w) / fixed[n])
    best.append((min(gains), np.mean(gains), trig, ramp, boost, alpha))
for b in sorted(best, reverse=True)[:5]: print("worst %.3f mean %.3f trig %s ramp %s boost %s alpha %s" % b)
