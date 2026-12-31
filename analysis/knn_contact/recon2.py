# -*- coding: utf-8 -*-
"""Recon of the new log (FN is live now, Wheel_T added)."""
import numpy as np, pandas as pd

CSV = r"C:\Users\Lenovo\OneDrive\Ozone_DataSampling_261128.csv"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]
g = lambda n: df[n].to_numpy(float)
t = g('Time')
dt = np.diff(t)
print("SHAPE", df.shape, "span %.2fs  dt med %.3fms -> fs %.1f" %
      (t[-1]-t[0], np.median(dt)*1e3, 1/np.median(dt)))
print("\nCHANNELS")
for c in df.columns:
    if c in ('Index', 'Time'): continue
    v = g(c)
    print(f"  {c:18s} min={v.min():9.2f} max={v.max():9.2f} mean={v.mean():9.2f} "
          f"nz={int(np.sum(np.abs(v)>1e-9)):6d}/{len(v)}")

T = g('Target_Length')*1e3
key = np.round(T, 3)
chg = np.flatnonzero(np.diff(key) != 0) + 1
edges = np.r_[0, chg, len(T)-1]
print("\nTarget_Length runs (dur>0.3s):")
for a, b in zip(edges[:-1], edges[1:]):
    dur = t[b]-t[a]
    if dur > 0.3:
        print(f"  [{a:6d}:{b:6d}] t={t[a]:7.2f}-{t[b]:7.2f}  dur={dur:6.2f}s  L={T[a]:6.1f}mm")
