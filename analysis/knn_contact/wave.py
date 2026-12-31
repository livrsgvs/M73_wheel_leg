# -*- coding: utf-8 -*-
import numpy as np, pandas as pd
CSV = r"C:\Users\Lenovo\OneDrive\Ozone_DataSampling_261128.csv"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]
g = lambda n: df[n].to_numpy(float)
t=g('Time'); FL=g('Left_Leg_FN'); FR=g('Right_Leg_FN')
L0=g('Left_Leg_L0')*1e3; T=g('Target_Length')*1e3; D=T-L0
Az=g('Accel_Z'); dL0=g('Left_Leg_d_L0'); th=g('Left_Leg_theta'); pit=g('Pitch_Angle')

for (a,b,lab) in [(73.6,78.2,'350mm event A (leg extends, Dmin=-24)'),
                  (139.0,142.6,'350mm event B (no extension, Dmin=+7)'),
                  (6.0,9.2,'167mm event (reference)')]:
    print("="*100); print(lab)
    print("  t     L0    D     dL0   theta  pitch |  FL     FR    "
          "| Az")
    m=(t>=a)&(t<=b)
    idx=np.flatnonzero(m)[::5]
    for k in idx:
        print(f"{t[k]:7.3f} {L0[k]:6.1f} {D[k]:7.1f} {dL0[k]:6.2f} {th[k]:6.3f} {pit[k]:6.3f} | "
              f"{FL[k]:7.1f} {FR[k]:7.1f} | {Az[k]:6.1f}")
