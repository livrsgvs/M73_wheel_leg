# -*- coding: utf-8 -*-
"""Fit an affine (leg-length dependent) boundary on D=Target-L0 and score it."""
import numpy as np, pandas as pd

CSV = r"C:\Users\Lenovo\Desktop\Ozone_DataSampling_261128.csv"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]
g = lambda n: df[n].to_numpy(float)
t = g('Time'); L0 = g('Left_Leg_L0'); Tg = g('Target_Length')
D = (Tg - L0)*1e3
FS = 500.3

plateaus = [("L=150", 0.0, 33.0), ("L=225", 34.5, 66.5), ("L=350", 69.5, 127.0)]
pl = np.zeros(len(t), int)
for i, (_, a, b) in enumerate(plateaus):
    pl[(t >= a) & (t < b)] = i + 1
sel = pl > 0

# pseudo-truth label: |D - median| > 30mm  (events are unambiguous, see histograms)
lab = np.zeros(len(t), bool)
for i, (_, a, b) in enumerate(plateaus):
    m = pl == i+1
    base = np.median(D[m])
    lab[m] = D[m] < base - 30.0

print(f"labelled: {sel.sum()} samples, air {lab[sel].sum()} ({100*lab[sel].mean():.1f}%)")

# --- 1) per-plateau optimal scalar threshold on D
print("\nper-plateau optimal threshold on D (mm):")
for i, (nm, _, _) in enumerate(plateaus):
    m = pl == i+1
    best = min(((D[m] - th < 0) != lab[m]).sum() for th in np.arange(-200, 40, 1))
    ths = [(th, ((D[m]-th < 0) != lab[m]).sum()) for th in np.arange(-200, 40, 1)]
    th, err = min(ths, key=lambda z: z[1])
    print(f"  {nm}: thr={th:+6.1f} mm  err={err/m.sum()*100:5.2f}%  ({err}/{m.sum()})")

# --- 2) joint affine boundary D < a*T + b   (grid search)
best = None
for a in np.arange(0.0, 0.80, 0.005):
    for b in np.arange(-260, -20, 1.0):
        err = ((D < a*Tg*1e3 + b) != lab)[sel].sum()
        if best is None or err < best[0]:
            best = (err, a, b)
err, a, b = best
print(f"\njoint affine: air iff  D < {a:.3f}*T[mm] + {b:.1f}   -> err={err/sel.sum()*100:.3f}% ({err}/{sel.sum()})")
for i, (nm, _, _) in enumerate(plateaus):
    m = pl == i+1
    pred = D < a*Tg*1e3 + b
    print(f"   {nm}: miss(air->ground)={((~pred)&lab)[m].sum():4d}  "
          f"false(gnd->air)={ (pred&~lab)[m].sum():4d}  of {m.sum()}")

# --- 3) separability margin in sigma
print("\nmargin in sigma (quiet std):")
for i, (nm, _, _) in enumerate(plateaus):
    m = pl == i+1
    q = D[m & ~lab]; s = D[m & lab]
    thr = a*Tg[m].mean()*1e3 + b
    print(f"  {nm}: Dq={q.mean():7.1f}(sd{q.std():5.2f})  Da={s.mean():7.1f}(sd{s.std():5.2f})  "
          f"thr={thr:6.1f}  sig=(thr-Da)/q.std()={((thr-s.mean())/q.std()):5.1f}  "
          f"overlap={100*np.mean(q < s.max()):5.1f}%")

# --- 4) event list + onset latency
print("\nevents (air iff fitted rule):")
pred = D < a*Tg*1e3 + b
d = np.diff(np.r_[0, pred.astype(int), 0]); st = np.flatnonzero(d != 0)
evs = [(st[i], st[i+1]) for i in range(0, len(st), 2)]
for s, e in evs:
    if not sel[s]: continue
    print(f"  t={t[s]:7.2f}..{t[e-1]:7.2f}  dur={(e-s)/FS:5.2f}s  "
          f"L={Tg[s]*1e3:5.0f}mm  Dmin={D[s:e].min():7.1f}  Dend={D[e-1]:7.1f}")

# --- 5) how fast does D itself move at onset (detector latency budget)
print("\nonset slew: time for D to fall 15mm from pre-event baseline")
for s, e in evs:
    if not sel[s] or s < 50: continue
    pre = D[s-50:s].mean()
    k = s
    while k < e and D[k] > pre - 15: k += 1
    if k < e:
        print(f"  t={t[s]:7.2f}  baseline={pre:6.1f}  reach -15mm in {(k-s)/FS*1e3:5.1f} ms")
