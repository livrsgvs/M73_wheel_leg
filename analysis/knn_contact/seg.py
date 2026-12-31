# -*- coding: utf-8 -*-
"""Segment the log into 1s blocks and expose the Target-L0 relation."""
import numpy as np, pandas as pd

CSV = r"C:\Users\Lenovo\Desktop\Ozone_DataSampling_261128.csv"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]

t = df['Time'].to_numpy(float)
L0 = df['Left_Leg_L0'].to_numpy(float)
Tg = df['Target_Length'].to_numpy(float)
D = Tg - L0
Az = df['Accel_Z'].to_numpy(float)
Vx = df['Vx'].to_numpy(float)
GP = df['GyroPitch'].to_numpy(float)
Th = df['Left_Leg_theta'].to_numpy(float)

fs = 1/np.median(np.diff(t))
print(f"fs={fs:.1f}Hz  N={len(t)}  D=Tg-L0: mean={D.mean()*1e3:.1f}mm min={D.min()*1e3:.1f} max={D.max()*1e3:.1f}")

print("\n t[s]   Tg[mm]  L0[mm]  D[mm]  Dmin  Dmax | Az_mean Az_min Az_max | Vx   |Th|max")
for k in range(int(t[-1])):
    m = (t >= k) & (t < k+1)
    if not m.any(): continue
    print(f"{k:5d}  {Tg[m].mean()*1e3:7.1f} {L0[m].mean()*1e3:7.1f} {D[m].mean()*1e3:7.1f} "
          f"{D[m].min()*1e3:6.1f} {D[m].max()*1e3:6.1f} | {Az[m].mean():7.2f} {Az[m].min():7.1f} {Az[m].max():6.1f} "
          f"| {Vx[m].mean():6.2f} {np.abs(Th[m]).max():5.2f}")
