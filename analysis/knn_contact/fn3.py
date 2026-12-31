# -*- coding: utf-8 -*-
"""Timing test: does the FN dip coincide with 'leg extended'(air) or with the landing impact?"""
import numpy as np, pandas as pd

CSV = r"C:\Users\Lenovo\OneDrive\Ozone_DataSampling_261128.csv"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]
g = lambda n: df[n].to_numpy(float)
t = g('Time'); FS = 500.0
FL = g('Left_Leg_FN'); L0 = g('Left_Leg_L0')*1e3; T = g('Target_Length')*1e3; D = T-L0
Az = g('Accel_Z'); dL0 = g('Left_Leg_d_L0'); Vx = g('Vx')

def ma(x, n): return np.convolve(x, np.ones(n)/n, 'same')
def rs(x, n): return np.nan_to_num(pd.Series(x).rolling(n, center=True).std().to_numpy(), nan=9)
static = (rs(dL0,250)<0.02)&(rs(Az,250)<0.6)&(rs(FL,250)<4.0)&(rs(T,250)<1e-6)&(np.abs(Vx)<0.35)
FA = ma(FL, 15)

for nm, a, b in [("167",0.0,33.8),("211",33.8,62.6),("350",62.7,145.8)]:
    m = (t>=a)&(t<b)
    ns = (~static & m).astype(int)
    e = np.diff(np.r_[0, ns, 0]); st = np.flatnonzero(e==1); en = np.flatnonzero(e==-1)
    print(f"=== L={nm}    event | t(FNmin) t(Dmin=extended) t(Dmax=compressed) t(|Az|max)")
    for s0,e0 in zip(st,en):
        if (e0-s0)/FS < 0.5: continue
        if np.abs(Az[s0:e0]).max() < 6: continue          # skip blips
        iF = s0+int(np.argmin(FA[s0:e0]))
        iD = s0+int(np.argmin(D[s0:e0]))     # most extended (air)
        iC = s0+int(np.argmax(D[s0:e0]))     # most compressed (impact)
        iA = s0+int(np.argmax(np.abs(Az[s0:e0])))
        dur = (e0-s0)/FS
        print(f"   t={t[s0]:7.2f} dur={dur:4.1f}s | {t[iF]:7.2f} {t[iD]:7.2f} {t[iC]:7.2f} {t[iA]:7.2f} "
              f"| FAmin={FA[iF]:6.1f} at D={D[iF]:6.1f} | D@FNmin={D[iF]:6.1f} Dmin={D[iD]:6.1f} Dmax={D[iC]:6.1f}")
