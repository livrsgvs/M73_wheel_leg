"""α 扫描段内频谱 + 主振荡幅度 + 与 d 的相位关系。"""
import numpy as np
import pandas as pd

P = r"D:\wheel_leg\UNI_0001_2026-11-26 11-06-30.csv"
df = pd.read_csv(P, encoding="utf-8-sig")
df.columns = ["t", "d1", "d2", "d3", "d4", "a", "TpL", "WTL", "TpR", "WTR", "L0", "x"]
df = df.iloc[1:].reset_index(drop=True)
t = df.t.values / 1000.0
t = t - t[0]
fs = 1.0 / np.median(np.diff(t))
print("fs = %.1f Hz, dt=%.4f s" % (fs, 1 / fs))

a = np.nan_to_num(df.a.values, nan=-1.0)
bnd = list(np.where(np.diff(a) != 0)[0] + 1)
segs = []
prev = 0
for b in bnd + [len(df)]:
    segs.append((prev, b - 1))
    prev = b
print("segs", [(round(t[s], 1), round(t[e], 1), df.a.values[s + 1]) for s, e in segs])


def spec(x, fs):
    x = np.asarray(x, float)
    x = x - x.mean()
    n = len(x)
    w = np.hanning(n)
    X = np.abs(np.fft.rfft(x * w)) * 2 / w.sum()
    f = np.fft.rfftfreq(n, 1 / fs)
    return f, X


print("\n=== 每段主频与幅值 ===")
print("%-6s %-6s %7s %7s %7s %7s %7s" % ("段", "信号", "峰频", "峰幅", "rms", "p95", "max"))
for s, e in segs:
    sl = slice(s, e + 1)
    tag = "α=%.1f" % df.a.values[s + 1]
    for nm in ["TpR", "WTR", "d1", "d3"]:
        x = df[nm].values[sl]
        f, X = spec(x, fs)
        m = f > 0.4
        pk = f[m][np.argmax(X[m])]
        print("%-6s %-6s %7.2f %7.3f %7.3f %7.3f %7.3f"
              % (tag, nm, pk, X[m].max(), np.sqrt((x ** 2).mean()),
                 np.percentile(np.abs(x), 95), np.abs(x).max()))
    print()

print("=== d3 与 TpR 的互谱（找 d 和力矩在 3-4 Hz 的相位）===")
for s, e in segs:
    sl = slice(s, e + 1)
    x = df.d3.values[sl] - df.d3.values[sl].mean()
    y = df.TpR.values[sl] - df.TpR.values[sl].mean()
    n = len(x)
    X = np.fft.rfft(x)
    Y = np.fft.rfft(y)
    f = np.fft.rfftfreq(n, 1 / fs)
    m = (f > 1.0) & (f < 8.0)
    C = X[m] * np.conj(Y[m])
    ph = np.degrees(np.angle(C.mean()))
    coh = np.abs(C.mean()) / (np.sqrt((np.abs(X[m]) ** 2).mean() * (np.abs(Y[m]) ** 2).mean()) + 1e-12)
    print("  α=%.1f  1-8Hz 平均相位 d3 相对 TpR = %+7.1f deg   相干=%0.2f" % (df.a.values[s + 1], ph, coh))

print("\n=== 每段内 0-8 Hz 带通后的 rms（去掉直流/漂移）===")
for s, e in segs:
    sl = slice(s, e + 1)
    out = []
    for nm in ["TpR", "TpL", "WTR", "d1", "d3"]:
        x = df[nm].values[sl]
        n = len(x)
        X = np.fft.rfft(x - x.mean())
        f = np.fft.rfftfreq(n, 1 / fs)
        X[(f < 0.4) | (f > 8)] = 0
        y = np.fft.irfft(X, n)
        out.append(np.sqrt((y ** 2).mean()))
    print("  α=%.1f  TpR=%5.3f TpL=%5.3f WTR=%5.3f d1=%5.3f d3=%5.3f"
          % (df.a.values[s + 1], *out))
