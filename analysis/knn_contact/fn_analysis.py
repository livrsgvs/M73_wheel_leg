# -*- coding: utf-8 -*-
"""Is FN enough? Per-leg-length ground vs air statistics of the FN support-force estimate."""
import numpy as np, pandas as pd

CSV = r"C:\Users\Lenovo\OneDrive\Ozone_DataSampling_261128.csv"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]
g = lambda n: df[n].to_numpy(float)
t = g('Time'); FS = 500.0
FL = g('Left_Leg_FN'); FR = g('Right_Leg_FN'); FA = 0.5*(FL+FR)
L0 = g('Left_Leg_L0')*1e3; T = g('Target_Length')*1e3; D = T - L0
Az = g('Accel_Z'); dL0 = g('Left_Leg_d_L0'); Vx = g('Vx')

def roll_std(x, n):
    s = pd.Series(x)
    return s.rolling(n, center=True).std().to_numpy()

N = 250  # 0.5 s
sdL0 = np.nan_to_num(roll_std(dL0, N), nan=9)
sdAz = np.nan_to_num(roll_std(Az, N), nan=9)
sdFN = np.nan_to_num(roll_std(FL, N), nan=9)
sdT  = np.nan_to_num(roll_std(T, N), nan=9)
static = (sdL0 < 0.02) & (sdAz < 0.6) & (sdFN < 4.0) & (sdT < 1e-6) & (np.abs(Vx) < 0.35)

plateaus = [("167", 0.0, 33.8), ("211", 33.8, 62.6), ("350", 62.7, 145.8)]
print(f"{'L':>5s} {'n_static':>8s} {'t_static%':>9s} | {'FN_ground mean+-sd':>20s} "
      f"{'min..max':>16s} | {'D_ground':>8s}")
base = {}
for nm, a, b in plateaus:
    m = (t >= a) & (t < b) & static
    base[nm] = (FL[m].mean(), FL[m].std(), np.median(D[m]))
    print(f"{nm:>5s} {m.sum():8d} {100*m.sum()/((t>=a)&(t<b)).sum():8.1f}% | "
          f"{FL[m].mean():8.1f} +- {FL[m].std():5.2f} {FR[m].mean():8.1f} | "
          f"{FL[m].min():7.1f}..{FL[m].max():6.1f} | {np.median(D[m]):8.1f}")

# ---- events = non-static runs -------------------------------------------
print("\nevents (non-static, dur>=0.15s):")
rows = []
for nm, a, b in plateaus:
    m = (t >= a) & (t < b)
    ns = (~static & m).astype(int)
    e = np.diff(np.r_[0, ns, 0]); st = np.flatnonzero(e == 1); en = np.flatnonzero(e == -1)
    for s0, e0 in zip(st, en):
        dur = (e0-s0)/FS
        if dur < 0.15: continue
        d0 = base[nm][0]
        # 'air' part = D at least 7 mm below the ground baseline
        ai = (D[s0:e0] < base[nm][2] - 7.0)
        rows.append(dict(L=nm, dur=dur, t0=t[s0], Azmax=np.abs(Az[s0:e0]).max(),
                         FNmin=FL[s0:e0].min(), FNair=FL[s0:e0][ai].mean() if ai.any() else np.nan,
                         Dmin=D[s0:e0].min(), fair=ai.mean()))
        print(f"  L={nm:>3s} t={t[s0]:7.2f} dur={dur:5.2f}s |Az|max={np.abs(Az[s0:e0]).max():5.1f} "
              f"FNmin={FL[s0:e0].min():7.1f} FNmean={FL[s0:e0].mean():6.1f} "
              f"air_frac={ai.mean()*100:4.0f}% Dmin={D[s0:e0].min():6.1f}")

ev = pd.DataFrame(rows)
print("\nper leg length summary:")
for nm, _, _ in plateaus:
    s = ev[ev.L == nm]
    if len(s) == 0: continue
    g0, gs, _ = base[nm]
    print(f"  L={nm}: n_ev={len(s):2d}  ground FN={g0:6.1f}+-{gs:4.2f} "
          f"| FNmin p50={s.FNmin.median():7.1f} max={s.FNmin.max():6.1f} "
          f"| FN_air p50={s.FNair.median():7.1f}  "
          f"| ratio(ground/FN_air)={g0/max(s.FNair.median(),1e-6):5.1f}")

# ---- does the shipped threshold catch them? ------------------------------
print("\nshipped thresholds  AIR: FN < 5 + 100*(L-0.115),  GND: FN > 40 + 240*(L-0.115)")
for nm, a, b in plateaus:
    Lm = T[(t >= a) & (t < b)].mean()/1000.0
    thr = 5 + 100*(Lm-0.115)
    thrg = 40 + 240*(Lm-0.115)
    m = (t >= a) & (t < b)
    g0 = base[nm][0]
    ns = (~static & m).astype(int)
    e = np.diff(np.r_[0, ns, 0]); st = np.flatnonzero(e == 1); en = np.flatnonzero(e == -1)
    hit = 0; tot = 0
    for s0, e0 in zip(st, en):
        if (e0-s0)/FS < 0.15: continue
        ai = D[s0:e0] < base[nm][2] - 7.0
        if not ai.any(): continue
        tot += 1
        # AIR_DET_CNT=15 consecutive samples below thr
        below = FL[s0:e0][ai] < thr
        run = np.convolve(below.astype(int), np.ones(15, int), 'valid')
        if run.size and run.max() >= 15: hit += 1
    print(f"  L={nm}: thr_air={thr:6.1f}N thr_gnd={thrg:6.1f}N  ground={g0:6.1f}N "
          f"({100*(g0-thr)/g0:4.0f}% headroom)  events caught {hit}/{tot}")
