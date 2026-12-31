# -*- coding: utf-8 -*-
"""FN evaluated at the airborne peak (max extension) vs at the landing peak (max compression)."""
import numpy as np, pandas as pd

CSV = r"C:\Users\Lenovo\OneDrive\Ozone_DataSampling_261128.csv"
df = pd.read_csv(CSV)
df.columns = [c.replace('((Balance_Chassis).', '').replace('(Balance_Chassis).', '')
               .replace(')', '').replace('(', '').replace('.', '_') for c in df.columns]
g = lambda n: df[n].to_numpy(float)
t=g('Time'); FS=500.0
FL=g('Left_Leg_FN'); FR=g('Right_Leg_FN')
L0=g('Left_Leg_L0')*1e3; T=g('Target_Length')*1e3; D=T-L0
Az=g('Accel_Z'); dL0=g('Left_Leg_d_L0'); Vx=g('Vx')
def ma(x,n): return np.convolve(x,np.ones(n)/n,'same')
def rs(x,n): return np.nan_to_num(pd.Series(x).rolling(n,center=True).std().to_numpy(),nan=9)
static=(rs(dL0,250)<0.02)&(rs(Az,250)<0.6)&(rs(FL,250)<4.0)&(rs(T,250)<1e-6)&(np.abs(Vx)<0.35)
FA=ma(FL,15); FA_R=ma(FR,15)

print(f"{'L':>5s} | {'ground FN':>16s} | {'FN at max-extension (air peak)':>32s} | "
      f"{'FN at max-compression (impact)':>32s}")
res={}
for nm,a,b in [("167",0.0,33.8),("211",33.8,62.6),("350",62.7,145.8)]:
    m=(t>=a)&(t<b); gm=m&static
    ns=(~static&m).astype(int); e=np.diff(np.r_[0,ns,0]); st=np.flatnonzero(e==1); en=np.flatnonzero(e==-1)
    ext=[]; comp=[]
    for s0,e0 in zip(st,en):
        if (e0-s0)/FS<0.5 or np.abs(Az[s0:e0]).max()<6: continue
        iD=s0+int(np.argmin(D[s0:e0])); iC=s0+int(np.argmax(D[s0:e0]))
        ext.append((FA[iD], D[iD])); comp.append((FA[iC], D[iC]))
    ext=np.array(ext); comp=np.array(comp)
    res[nm]=(FL[gm].mean(), FL[gm].std(), ext, comp)
    print(f"{nm:>5s} | {FL[gm].mean():6.1f}+-{FL[gm].std():4.2f} | "
          f"n={len(ext):2d} FA p50={np.median(ext[:,0]):6.1f} min={ext[:,0].min():6.1f} "
          f"D p50={np.median(ext[:,1]):6.1f} | "
          f"n={len(comp):2d} FA p50={np.median(comp[:,0]):6.1f} min={comp[:,0].min():6.1f} "
          f"D p50={np.median(comp[:,1]):6.1f}")

print("\ncorrelation inside non-static windows:")
for nm,a,b in [("167",0.0,33.8),("211",33.8,62.6),("350",62.7,145.8)]:
    m=(t>=a)&(t<b)&(~static)
    print(f"  L={nm}: corr(FN,D)={np.corrcoef(FA[m],D[m])[0,1]:+.3f}   "
          f"corr(FN,Az)={np.corrcoef(FA[m],Az[m])[0,1]:+.3f}   "
          f"corr(FN,dD/dt)={np.corrcoef(FA[m],-ma(dL0[m],15)*1e3)[0,1]:+.3f}")

# plot data: 145 s at 100 Hz decimation -> min/max per 40ms column
NCOL=1600
edges=np.linspace(0,t[-1],NCOL+1); ci=np.clip(np.digitize(t,edges)-1,0,NCOL-1)
lines=[]
for c in range(NCOL):
    m=ci==c
    if not m.any(): continue
    Lm=T[m].mean()/1000.0
    lines.append(f"A {c} {FA[m].min():.1f} {FA[m].max():.1f} {5+100*(Lm-0.115):.1f} 65.0")
for c in range(NCOL):
    m=ci==c
    if not m.any(): continue
    lines.append(f"D {c} {D[m].min():.1f} {D[m].max():.1f}")
lines.append("P " + " ".join(f"{nm}:{res[nm][0]:.1f}:{res[nm][1]:.2f}:{np.median(res[nm][2][:,0]):.1f}:{np.median(res[nm][3][:,0]):.1f}" for nm in ("167","211","350")))
open(r"D:\wheel_leg\ZLLC_2026_M63_HK\analysis\knn_contact\fndata.txt","w").write("\n".join(lines)+"\n")
print("\nwrote fndata.txt", len(lines))
