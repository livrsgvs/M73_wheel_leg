# -*- coding: utf-8 -*-
"""Per-leg-length separation of 'quiet/ground' vs 'lifted/air' on D = Target - L0."""
import numpy as np, pandas as pd

CSV = r"C:\Users\Lenovo\Desktop\Ozone_DataSampling_261128.csv"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]
g = lambda n: df[n].to_numpy(float)

t  = g('Time'); L0 = g('Left_Leg_L0'); Tg = g('Target_Length')
D  = (Tg - L0) * 1e3           # mm, >0 = leg shorter than target
Az = g('Accel_Z'); Vx = g('Vx'); GP = g('GyroPitch')
th = g('Left_Leg_theta'); dth = g('Left_Leg_d_theta'); dL0 = g('Left_Leg_d_L0')
pitch = g('Pitch_Angle')

# three leg-length plateaus (ramp 67-69s excluded)
plateaus = [("L=150", 0.0, 33.0), ("L=225", 34.5, 66.5), ("L=350", 69.5, 127.0)]

print("="*104)
print(f"{'plateau':8s} {'n':>6s} {'Tg':>7s} | {'D_quiet':>8s} {'std':>6s} | {'D_air':>8s} {'std':>6s} "
      f"| {'gap':>6s} | {'events':>6s} {'air%':>5s} {'maxdur':>6s}")
print("="*104)
rows = []
for name, a, b in plateaus:
    m = (t >= a) & (t < b)
    d = D[m]; T = Tg[m].mean()*1e3
    base = np.median(d)
    air = d < (base - 30.0)
    quiet = ~air
    # contiguous air events
    idx = np.flatnonzero(np.diff(np.r_[0, air.astype(int), 0]) != 0)
    ev = [(idx[i], idx[i+1]) for i in range(0, len(idx), 2)]
    durs = [(e-s)/500.3 for s, e in ev]
    air_s = d[air]
    q_s = d[quiet]
    print(f"{name:8s} {m.sum():6d} {T:7.1f} | {q_s.mean():8.1f} {q_s.std():6.2f} | "
          f"{air_s.mean():8.1f} {air_s.std():6.2f} | {q_s.mean()-air_s.mean():6.1f} | "
          f"{len(ev):6d} {100*air.mean():5.1f} {max(durs) if durs else 0:6.2f}")
    rows.append((T, q_s.mean(), q_s.std(), air_s.mean(), air_s.std(), len(ev), max(durs) if durs else 0))

print("\nD distribution (mm) per plateau, 5mm bins:")
for name, a, b in plateaus:
    m = (t >= a) & (t < b); d = D[m]
    lo, hi = np.floor(d.min()/10)*10, np.ceil(d.max()/10)*10
    bins = np.arange(lo, hi+10, 10)
    h, _ = np.histogram(d, bins)
    print(f"\n  {name}:  range {d.min():.0f}..{d.max():.0f} mm")
    for k in range(len(h)):
        if h[k]:
            print(f"    {bins[k]:6.0f}..{bins[k+1]:4.0f} {'#'*int(60*h[k]/h.max()):60s} {h[k]}")

# linear fit of the two borders vs Target
print("\n--- fit threshold vs Target_L0 ---")
T_ = np.array([r[0] for r in rows])
q_ = np.array([r[1] for r in rows])
a_ = np.array([r[3] for r in rows])
for lab, y in (("quiet", q_), ("air", a_)):
    c = np.polyfit(T_, y, 1)
    print(f"  {lab:5s}: D = {c[0]:+.4f}*T + {c[1]:+8.3f}   (T in mm, D in mm)  "
          f"resid={np.round(y-np.polyval(c,T_),1)}")

# transient: how big is Az / dL0 during lift onsets
m = np.ones(len(t), bool)
print(f"\nAz  quiet: p1={np.percentile(Az[m],1):+.2f} p99={np.percentile(Az[m],99):+.2f}  "
      f"abs max={np.abs(Az).max():.2f}")
print(f"dL0 abs: p99={np.percentile(np.abs(dL0),99):.3f} m/s   max={np.abs(dL0).max():.3f}")
print(f"|GyroPitch| p99={np.percentile(np.abs(GP),99):.3f} rad/s max={np.abs(GP).max():.3f}")
print(f"|theta| p99={np.percentile(np.abs(th),99):.3f} max={np.abs(th).max():.3f} rad")
print(f"|pitch| p99={np.percentile(np.abs(pitch),99):.4f} max={np.abs(pitch).max():.4f} rad")
print(f"|Vx|    p99={np.percentile(np.abs(Vx),99):.3f} max={np.abs(Vx).max():.3f} m/s")
