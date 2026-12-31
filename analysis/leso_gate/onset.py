"""11-22-39 日志：α 切到 1.0 前后的抖振起始。"""
import numpy as np
import pandas as pd

P = r"D:\wheel_leg\UNI_0001_2026-11-26 11-22-39.csv"
df = pd.read_csv(P, encoding="utf-8-sig")
df.columns = ["t", "d1", "d2", "d3", "d4", "a", "TpL", "WTL", "TpR", "WTR", "L0", "x"]
df = df.iloc[1:].reset_index(drop=True)
t = df.t.values / 1000.0
t = t - t[0]
fs = 1.0 / np.median(np.diff(t))
print("dur %.1f s  n=%d  fs=%.1f Hz  L0=%.4f" % (t[-1], len(df), fs, df.L0.median()))

a = np.nan_to_num(df.a.values, nan=-1.0)
bnd = list(np.where(np.diff(a) != 0)[0] + 1)
segs, prev = [], 0
for b in bnd + [len(df)]:
    segs.append((prev, b - 1))
    prev = b
print("segs:", [(round(t[s], 1), round(t[e], 1), round(df.a.values[s + 1], 2)) for s, e in segs])

print("\n=== 每段 rms ===")
print("%-5s %7s %7s %7s %7s %7s %7s %7s %7s" %
      ("α", "TpR", "TpL", "WTR", "WTL", "d1", "d2", "d3", "d4"))
for s, e in segs:
    sl = slice(s, e + 1)
    v = [np.sqrt((df[k].values[sl] ** 2).mean()) for k in ["TpR", "TpL", "WTR", "WTL", "d1", "d2", "d3", "d4"]]
    print("%-5.1f %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f" % (df.a.values[s + 1], *v))

# 以 2 s 窗滑一遍，看抖起来的具体时刻
print("\n=== 2 s 滑窗：TpR 的 rms / 峰峰值 / 主频 ===")
print("  t      a     TpRrms  TpRptp  f_peak  d1rms   WTRrms")
for t0 in np.arange(0, t[-1] - 2, 1.0):
    m = (t >= t0) & (t < t0 + 2)
    if m.sum() < 20:
        continue
    x = df.TpR.values[m]
    r = np.sqrt((x ** 2).mean())
    ptp = x.max() - x.min()
    y = x - x.mean()
    n = len(y)
    w = np.hanning(n)
    X = np.abs(np.fft.rfft(y * w)) * 2 / w.sum()
    f = np.fft.rfftfreq(n, 1 / fs)
    sel = (f > 0.5) & (f < 12)
    fp = f[sel][np.argmax(X[sel])]
    print("%6.1f %5.1f  %6.3f  %6.3f  %6.2f  %6.3f  %6.3f"
          % (t0, df.a.values[m][0], r, ptp, fp,
             np.sqrt((df.d1.values[m] ** 2).mean()),
             np.sqrt((df.WTR.values[m] ** 2).mean())))
