"""α 扫描实验分析：判断 d 是"真扰动"还是"自参考"。

代码里补偿接成 Tp = -LQR + α·d。若 d 里含 k·Tp（自参考），闭环增益 = 1/(1-α·k)：
  α=0.2 -> ~1.25x, α=0.5 -> ~2x, α=1.0 -> 发散
若 d 是真扰动，d 不随 α 变，Tp 里多出来的只是"抵消项"。
"""
import numpy as np
import pandas as pd

P = r"D:\wheel_leg\UNI_0001_2026-11-26 11-06-30.csv"
df = pd.read_csv(P, encoding="utf-8-sig")
df.columns = ["t", "d1", "d2", "d3", "d4", "a", "TpL", "WTL", "TpR", "WTR", "L0", "x"]
df = df.iloc[1:].reset_index(drop=True)          # 第一行时间戳是脏的
t = df.t.values / 1000.0
t = t - t[0]

segs = [(0, 1149), (1150, 2070), (2071, len(df) - 1)]
labels = {0: "α=0.2", 1150: "α=0.5", 2071: "α=1.0"}


def rms(x):
    return np.sqrt((x ** 2).mean())


def slope(x, y):
    A = np.vstack([x, np.ones_like(x)]).T
    k, c = np.linalg.lstsq(A, y, rcond=None)[0]
    return k, c, np.corrcoef(x, y)[0, 1]


print("=== 每段基本量（rms, N·m）===")
print("%-7s %6s %7s %7s %7s %7s %7s %7s %7s" %
      ("段", "时长s", "TpR", "TpL", "WTR", "d1", "d2", "d3", "d4"))
rows = []
for a, b in segs:
    s = df.iloc[a:b + 1]
    dur = t[b] - t[a]
    v = [rms(s.TpR), rms(s.TpL), rms(s.WTR), rms(s.d1), rms(s.d2), rms(s.d3), rms(s.d4)]
    rows.append((labels[a], dur, v))
    print("%-7s %6.1f %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f" % (labels[a], dur, *v))

base = rows[0][2]
print("\n=== 相对 α=0.2 的变化倍数 ===")
print("%-7s %7s %7s %7s %7s %7s %7s %7s" % ("段", "TpR", "TpL", "WTR", "d1", "d2", "d3", "d4"))
for nm, dur, v in rows:
    print("%-7s %7.2f %7.2f %7.2f %7.2f %7.2f %7.2f %7.2f"
          % (nm, *[vv / bb for vv, bb in zip(v, base)]))

print("\n=== d 对 Tp 的回归（同段内）：若 k 不随 α 变，说明 d 只是跟着 Tp 走 ===")
print("%-7s %-5s %7s %7s %7s" % ("段", "对", "slope", "offset", "R"))
for a, b in segs:
    s = df.iloc[a:b + 1]
    for dn, tn in [("d1", "TpR"), ("d2", "TpL"), ("d3", "WTR"), ("d4", "WTL")]:
        k, c, r = slope(s[tn].values, s[dn].values)
        print("%-7s d/%s %7.3f %7.3f %7.3f" % (labels[a], tn, k, c, r))
    print()


def lpf(x, tau_ms, tms):
    a = 1 - np.exp(-np.median(np.diff(tms)) / tau_ms)
    y = np.empty_like(x)
    s = x[0]
    for i in range(len(x)):
        s += (x[i] - s) * a
        y[i] = s
    return y


tm = np.diff(t, prepend=t[0] - np.median(np.diff(t))) * 1000.0
print("=== 全段拟合 d1 = k·LPF(TpR, tau) + c ===")
best = None
for tau in [30, 50, 80, 100, 120, 150, 200]:
    y = lpf(df.TpR.values, tau, tm)
    k, c, r = slope(y, df.d1.values)
    if best is None or r * r > best[0]:
        best = (r * r, tau, k, c)
    print("  tau=%4d ms  k=%+6.3f c=%+6.3f R2=%.3f" % (tau, k, c, r * r))
print("  最佳: tau=%d ms k=%.3f c=%.3f R2=%.3f" % (best[1], best[2], best[3], best[0]))
