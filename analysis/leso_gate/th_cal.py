"""在这份日志的干净段（α=0.2，0~42 s）上重定模式阈值。"""
import numpy as np
import pandas as pd

P = r"D:\wheel_leg\UNI_0001_2026-11-26 11-22-39.csv"
df = pd.read_csv(P, encoding="utf-8-sig")
df.columns = ["t", "d1", "d2", "d3", "d4", "a", "TpL", "WTL", "TpR", "WTR", "L0", "x"]
df = df.iloc[1:].reset_index(drop=True)
t = df.t.values / 1000.0
t = t - t[0]

m = t < 42.0
d = df.loc[m, ["d1", "d2", "d3", "d4"]].values
print("干净段 0~42 s (α=0.2), n=%d" % m.sum())
print("bias (mean):", np.round(d.mean(axis=0), 3))
pitch = (d[:, 0] - d[:, 1]) / 2
common = (d[:, 0] + d[:, 1]) / 2
yaw = (d[:, 2] - d[:, 3]) / 2
longi = (d[:, 2] + d[:, 3]) / 2
print("\n%-7s %7s %7s %7s %7s %7s" % ("mode", "bias", "std", "p99.9", "max", "3x p99.9"))
for nm, s in [("pitch", pitch), ("common", common), ("yaw", yaw), ("long", longi)]:
    a = np.abs(s - s.mean())
    print("%-7s %7.3f %7.3f %7.3f %7.3f %7.3f" % (nm, s.mean(), s.std(), np.percentile(a, 99.9), a.max(),
                                                  3 * np.percentile(a, 99.9)))

print("\n=== 同一段里 d 的绝对值分位数（旧阈值 5/5/1.5/1.5 的余量）===")
for i, nm in enumerate(["d1", "d2", "d3", "d4"]):
    a = np.abs(d[:, i])
    th = 5.0 if i < 2 else 1.5
    print("  %s: p99=%.3f max=%.3f  阈值%.1f  -> 占用余量 %.0f%%"
          % (nm, np.percentile(a, 99), a.max(), th, 100 * np.percentile(a, 99) / th))
