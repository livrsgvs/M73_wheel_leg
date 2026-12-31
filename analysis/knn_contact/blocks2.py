# -*- coding: utf-8 -*-
import numpy as np, pandas as pd
CSV = r"C:\Users\Lenovo\OneDrive\Ozone_DataSampling_261128.csv"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]
g = lambda n: df[n].to_numpy(float)
t=g('Time'); FL=g('Left_Leg_FN'); FR=g('Right_Leg_FN')
L0=g('Left_Leg_L0')*1e3; T=g('Target_Length')*1e3; D=T-L0
Az=g('Accel_Z'); dL0=g('Left_Leg_d_L0'); WT=g('Left_Leg_Wheel_T')
print(" t[s]  Tgt  L0    D   | FL_mean FL_min FL_max | FR_mean | Az_min Az_max | dL0max | WT")
for k in range(int(t[-1])+1):
    m=(t>=k)&(t<k+1)
    if not m.any(): continue
    print(f"{k:5d} {T[m].mean():6.1f} {L0[m].mean():6.1f} {D[m].mean():7.1f} | "
          f"{FL[m].mean():7.1f} {FL[m].min():7.1f} {FL[m].max():7.1f} | {FR[m].mean():7.1f} | "
          f"{Az[m].min():7.1f} {Az[m].max():6.1f} | {np.abs(dL0[m]).max():5.2f} | {WT[m].mean():6.1f}")
