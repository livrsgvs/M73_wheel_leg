# -*- coding: utf-8 -*-
"""Recon of Ozone_DataSampling CSV: structure, sample rate, channels, FN liveness."""
import sys, numpy as np, pandas as pd

CSV = r"C:\Users\Lenovo\Desktop\Ozone_DataSampling_261128.csv"

df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '')
               .replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '')
               .replace('.', '_')
              for c in df.columns]
print("COLS:", list(df.columns))
print("SHAPE:", df.shape)

t = df['Time'].to_numpy(float)
dt = np.diff(t)
print(f"\nTIME: {t[0]:.3f} .. {t[-1]:.3f} s  span={t[-1]-t[0]:.2f}s")
print(f"DT  : mean={dt.mean()*1e3:.3f} ms  median={np.median(dt)*1e3:.3f} ms  "
      f"min={dt.min()*1e3:.3f}  max={dt.max()*1e3:.3f}  -> fs={1/np.median(dt):.1f} Hz")

def stat(name):
    v = df[name].to_numpy(float)
    nz = int(np.sum(np.abs(v) > 1e-9))
    print(f"  {name:18s} min={v.min():10.4f} max={v.max():10.4f} "
          f"mean={v.mean():10.4f} std={v.std():9.4f} nz={nz}/{len(v)} uniq={len(np.unique(np.round(v,6)))}")

print("\nCHANNELS:")
for c in df.columns:
    if c in ('Index', 'Time'):
        continue
    stat(c)

print("\nTARGET_LENGTH plateaus:")
tl = df['Target_Length'].to_numpy(float)
key = np.round(tl, 6)
chg = np.flatnonzero(np.diff(key) != 0) + 1
edges = np.r_[0, chg, len(tl)]
print(f"  {len(edges)-1} segments")
for a, b in zip(edges[:-1], edges[1:]):
    print(f"   [{a:6d}:{b:6d}]  t={t[a]:7.2f}-{t[b]:7.2f}s  dur={(t[b-1]-t[a]):6.2f}s  "
          f"Target_L0={key[a]*1e3:6.1f}mm  L0={df['Left_Leg_L0'].iloc[a:b].mean()*1e3:6.1f}mm")

print("\nACCEL_Z sign/level sanity: mean=%.3f std=%.3f" % (df['Accel_Z'].mean(), df['Accel_Z'].std()))
print("FN(front/back?) correlation:", np.corrcoef(df['Right_Leg_FN'], df['Left_Leg_FN'])[0, 1])
