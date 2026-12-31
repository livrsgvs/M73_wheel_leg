"""α 扫描的决定性指标：d 随 α 的缩放律。

若 d 是真扰动估计 δ，而补偿接成 u = u_lqr - α·d（代码 Tp = -LQR + α·d，
即 u_model = LQR - α·d），观测器看到的是残差，则稳态解：
    d = δ - α·d   =>   d = δ/(1+α)
预测（相对 α=0.2）： 1 : 0.833/1.20=0.833  ->  α=0.5: 0.667/0.833=0.800,
                     α=1.0: 0.500/0.833=0.600
若 d 是自参考（d ∝ u），则 |d| 应随 α 增大而增大（1/(1-α)）。
"""
import numpy as np
import pandas as pd

P = r"D:\wheel_leg\UNI_0001_2026-11-26 11-06-30.csv"
df = pd.read_csv(P, encoding="utf-8-sig")
df.columns = ["t", "d1", "d2", "d3", "d4", "a", "TpL", "WTL", "TpR", "WTR", "L0", "x"]
df = df.iloc[1:].reset_index(drop=True)
t = df.t.values / 1000.0
t = t - t[0]

a = np.nan_to_num(df.a.values, nan=-1.0)
bnd = list(np.where(np.diff(a) != 0)[0] + 1)
segs, prev = [], 0
for b in bnd + [len(df)]:
    segs.append((prev, b - 1))
    prev = b

print("=== 各段 d 的幅值（rms）与 1/(1+α) 预测 ===")
print("%-6s %8s %8s %8s %8s | %8s %8s %8s %8s" %
      ("段", "d1", "d2", "d3", "d4", "预d1", "预d2", "预d3", "预d4"))
ref = None
res = {}
for s, e in segs:
    sl = slice(s, e + 1)
    v = [np.sqrt((df[k].values[sl] ** 2).mean()) for k in ["d1", "d2", "d3", "d4"]]
    al = df.a.values[s + 1]
    res[al] = v
    if ref is None:
        ref = v
        pred = [1.0] * 4
    else:
        pred = [x / (1 + al) / (ref[0] / (1 + df.a.values[segs[0][0] + 1])) for x in ref]
        pred = [(ref[k] / (1 + df.a.values[segs[0][0] + 1])) / (1 + al) for k in range(4)]
    print("%-6.1f %8.3f %8.3f %8.3f %8.3f | %8.3f %8.3f %8.3f %8.3f"
          % (al, *v, *pred))

print("\n=== 归一化到 α=0.2 ===")
print("%-6s %7s %7s %7s %7s | %s" % ("α", "d1", "d2", "d3", "d4", "理论 1/(1+α) 归一"))
for al in sorted(res):
    v = res[al]
    ratio = [x / ref[k] for k, x in enumerate(v)]
    th = ((1 + 0.2) / (1 + al))
    print("%-6.1f %7.3f %7.3f %7.3f %7.3f | %.3f" % (al, *ratio, th))

print("\n=== 只取“安静段”再算一遍（每段内 TpR 1 s 滚动 std 最低的 40% 样本）===")
for s, e in segs:
    sl = slice(s, e + 1)
    sub = df.iloc[sl]
    r = np.convolve(sub.TpR.values ** 2, np.ones(40) / 40, mode="same")
    thr = np.percentile(r, 40)
    m = r <= thr
    v = [np.sqrt((sub[k].values[m] ** 2).mean()) for k in ["d1", "d2", "d3", "d4"]]
    T = np.sqrt((sub.TpR.values[m] ** 2).mean())
    print("  α=%.1f  d1=%6.3f d2=%6.3f d3=%6.3f d4=%6.3f | TpR=%6.3f WTR=%6.3f  (n=%d)"
          % (df.a.values[s + 1], *v, T, np.sqrt((sub.WTR.values[m] ** 2).mean()), m.sum()))

print("\n=== 自参考假设的预测（|d| 应涨 1/(1-α)）===")
print("  α=0.2 -> 1.00 ; α=0.5 -> 1.67 ; α=1.0 -> 无穷（发散）")
