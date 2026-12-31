# -*- coding: utf-8 -*-
"""Emit plotting data (time bars, per-plateau quantiles, L=350 histogram)."""
import numpy as np, pandas as pd

CSV = r"C:\Users\Lenovo\Desktop\Ozone_DataSampling_261128.csv"
OUT = r"D:\wheel_leg\ZLLC_2026_M63_HK\analysis\knn_contact\plotdata.txt"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]
g = lambda n: df[n].to_numpy(float)
t = g('Time'); L0m = g('Left_Leg_L0')*1e3; T = g('Target_Length')*1e3
D = T - L0m

plateaus = [("150", 0.0, 33.0), ("225", 34.5, 66.5), ("350", 69.5, 127.0)]
lines = []
NCOL = 1600
edges = np.linspace(0, t[-1], NCOL+1)
ci = np.clip(np.digitize(t, edges) - 1, 0, NCOL-1)
for c in range(NCOL):
    m = ci == c
    if not m.any():
        continue
    thr = 0.087*T[m].mean() - 45.0
    lines.append(f"A {c} {D[m].min():.1f} {D[m].max():.1f} {thr:.1f}")

for name, a, b in plateaus:
    m = (t >= a) & (t < b)
    d = D[m]
    q = np.percentile(d, [1, 5, 25, 50, 75, 95, 99])
    air = d < np.median(d) - 30
    qa = np.percentile(d[air], [1, 5, 25, 50, 75, 95, 99]) if air.any() else np.zeros(7)
    lines.append("P %s %.1f " % (name, T[m].mean()) + " ".join("%.1f" % v for v in q)
                 + " " + " ".join("%.1f" % v for v in qa) + f" {100*air.mean():.1f}")
    print(f"L={name}: p1..99 = {np.round(q,1)}  air={np.round(qa,1)}  air%={100*air.mean():.1f}")

# closeup histogram at L=350, 2 mm bins -30..+45
m = (t >= 69.5) & (t < 127.0)
h, e = np.histogram(D[m], np.arange(-30, 46, 2))
lines.append("H " + " ".join(str(v) for v in h))
print("hist350 bins -30..44:", list(zip(e[:-1].astype(int), h)))

open(OUT, 'w').write("\n".join(lines) + "\n")
print("wrote", OUT, len(lines), "lines")
