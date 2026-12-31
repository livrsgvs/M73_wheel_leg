"""判别 d 到底是"真扰动"还是"被自己的输入污染"。

三个独立判据：
 1) d 与 u 的时延：跨相关峰在哪一侧。
    若 d 领先 u  -> u 在响应扰动（d 是原因，真扰动）
    若 d 滞后 u ~50-150 ms -> d 是 u 的低通副本（输入污染）
 2) 相干/相位 vs 频率：真扰动只会在闭环带宽内满足 d ≈ -u（高频应解耦）；
    无记忆别名则在所有频率都保持固定相位、高相干。
 3) 与"未被观测器建模的输入"的相关性：F0（腿轴向力）根本没进模型，
    d 里应该能看到它的影子。
"""
import numpy as np
import pandas as pd

P = r"C:\Users\Lenovo\Ozone_DataSampling_26102344.csv"
df = pd.read_csv(P)
t = df["Time"].to_numpy(float)
t = t - t[0]
K = {"d1": "((Balance_Chassis).LESO_X_hat_Data).d1",
     "d2": "((Balance_Chassis).LESO_X_hat_Data).d2",
     "d3": "((Balance_Chassis).LESO_X_hat_Data).d3",
     "d4": "((Balance_Chassis).LESO_X_hat_Data).d4",
     "TpL": "((Balance_Chassis).Left_Leg).Tp",
     "TpR": "((Balance_Chassis).Right_Leg).Tp",
     "WTL": "((Balance_Chassis).Left_Leg).Wheel_T",
     "WTR": "((Balance_Chassis).Right_Leg).Wheel_T",
     "flag": "(Balance_Chassis).LESO_flag"}
D = {k: df[v].to_numpy(float) for k, v in K.items()}
fs = 1000.0


def xcorr_lag(a, b, maxlag=400):
    a = a - a.mean()
    b = b - b.mean()
    a = a / a.std()
    b = b / b.std()
    best, bestv = 0, -9
    out = []
    for L in range(-maxlag, maxlag + 1):
        if L >= 0:
            v = np.mean(a[L:] * b[:len(b) - L])
        else:
            v = np.mean(a[:L] * b[-L:])
        out.append((L, v))
        if v > bestv:
            bestv, best = v, L
    return best, bestv, out


print("=== 1) 跨相关峰值时延（正 = d 滞后 u）===")
for dn, un in [("d1", "TpL"), ("d1", "TpR"), ("d2", "TpL"), ("d3", "WTR"), ("d4", "WTL")]:
    lag, v, _ = xcorr_lag(D[dn], D[un])
    print("  d/%-4s vs %-4s 峰值 lag = %+4d ms   峰相关 = %.3f" % (dn, un, lag, v))

print("\n=== 2) 分频段 cross-coherence / 相位（d1 vs TpR）===")


def bandpass(x, lo, hi):
    n = len(x)
    f = np.fft.rfftfreq(n, 1 / fs)
    X = np.fft.rfft(x - x.mean())
    m = (f >= lo) & (f < hi)
    Y = np.zeros_like(X)
    Y[m] = X[m]
    return np.fft.irfft(Y, n)


bands = [(0.2, 0.5), (0.5, 1.0), (1.0, 2.0), (2.0, 3.0), (3.0, 5.0),
         (5.0, 10.0), (10.0, 30.0), (30.0, 100.0)]
print("   频段         rms(d1)  rms(TpR)   corr    相位(d 相对 u)")
for lo, hi in bands:
    a = bandpass(D["d1"], lo, hi)
    b = bandpass(D["TpR"], lo, hi)
    c = np.corrcoef(a, b)[0, 1]
    # 相位用解析信号求
    fa = np.fft.fft(a)
    fb = np.fft.fft(b)
    f = np.fft.fftfreq(len(a), 1 / fs)
    m = (f >= lo) & (f < hi)
    C = np.sum(fa[m] * np.conj(fb[m]))
    ph = np.degrees(np.angle(C))
    print("  %5.1f-%5.1f Hz  %7.3f  %8.3f   %+6.3f    %+7.1f deg" %
          (lo, hi, np.sqrt((a ** 2).mean()), np.sqrt((b ** 2).mean()), c, ph))
