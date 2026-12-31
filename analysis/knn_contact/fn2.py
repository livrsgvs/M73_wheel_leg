# -*- coding: utf-8 -*-
"""Detector-eye view of FN: what a 30 ms / 200 ms moving average would see."""
import numpy as np, pandas as pd

CSV = r"C:\Users\Lenovo\OneDrive\Ozone_DataSampling_261128.csv"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]
g = lambda n: df[n].to_numpy(float)
t = g('Time'); FS = 500.0
FL = g('Left_Leg_FN'); FR = g('Right_Leg_FN')
L0 = g('Left_Leg_L0')*1e3; T = g('Target_Length')*1e3; D = T - L0
Az = g('Accel_Z'); dL0 = g('Left_Leg_d_L0'); Vx = g('Vx')

def ma(x, n):
    return np.convolve(x, np.ones(n)/n, 'same')
def rs(x, n):
    return np.nan_to_num(pd.Series(x).rolling(n, center=True).std().to_numpy(), nan=9)

static = (rs(dL0,250) < 0.02) & (rs(Az,250) < 0.6) & (rs(FL,250) < 4.0) & (rs(T,250) < 1e-6) & (np.abs(Vx) < 0.35)

plateaus = [("167", 0.0, 33.8), ("211", 33.8, 62.6), ("350", 62.7, 145.8)]
print(f"{'L':>5s} | {'ground FN  mean+-sd':>21s} {'min..max':>15s} | "
      f"{'event FNmin(30ms)':>18s} {'(200ms)':>9s} | {'current thr':>11s} {'verdict':>8s}")
for nm, a, b in plateaus:
    m = (t >= a) & (t < b)
    gm = m & static
    g0, gs = FL[gm].mean(), FL[gm].std()
    Lm = T[m].mean()/1000.0
    thr = 5 + 100*(Lm-0.115)
    # events
    ns = (~static & m).astype(int)
    e = np.diff(np.r_[0, ns, 0]); st = np.flatnonzero(e == 1); en = np.flatnonzero(e == -1)
    a30 = []; a200 = []
    for s0, e0 in zip(st, en):
        if (e0-s0)/FS < 0.3: continue
        seg = FL[s0:e0]
        a30.append(ma(seg, 15).min())
        a200.append(ma(seg, 100).min())
    a30, a200 = np.array(a30), np.array(a200)
    print(f"{nm:>5s} | {g0:9.1f} +- {gs:5.2f} {FL[gm].min():7.1f}..{FL[gm].max():6.1f} | "
          f"{np.median(a30):8.1f} (max {a30.max():6.1f}) {np.median(a200):7.1f} | "
          f"{thr:11.1f} | {'OK' if g0-3*gs > thr else 'NO':>8s}")

print("\nper-event detail (FN):")
for nm, a, b in plateaus:
    m = (t >= a) & (t < b)
    gm = m & static
    g0 = FL[gm].mean(); gs = FL[gm].std()
    ns = (~static & m).astype(int)
    e = np.diff(np.r_[0, ns, 0]); st = np.flatnonzero(e == 1); en = np.flatnonzero(e == -1)
    print(f"--- L={nm}  ground {g0:.1f}+-{gs:.2f}")
    for s0, e0 in zip(st, en):
        if (e0-s0)/FS < 0.3: continue
        seg = FL[s0:e0]
        m30 = ma(seg, 15)
        idx = np.argsort(m30)[:1][0]
        print(f"   t={t[s0]:7.2f} dur={(e0-s0)/FS:5.2f}s  FNmean={seg.mean():6.1f} "
              f"FNmin={seg.min():7.1f}  FN_MA30min={m30.min():7.1f} @t={t[s0+idx]:7.2f}  "
              f"Dmin={D[s0:e0].min():6.1f} Dmax={D[s0:e0].max():6.1f} |Az|max={np.abs(Az[s0:e0]).max():5.1f}")
