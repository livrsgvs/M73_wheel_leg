"""最简方案验证：判据只看 d1/d2，注入 = LPF(40ms) x 0.5 x 限幅，增益一阶平滑。"""
import numpy as np
import pandas as pd

CSV = r"D:\wheel_leg\UNI_0001_2026-11-26 10-04-52.csv"
TAU_LP = 0.040
K_MAX = 0.5
LIM = np.array([2.0, 2.0, 0.5, 0.5])      # d1,d2 -> 腿 ; d3,d4 -> 轮
TH = 5.0
TAU_K = 0.030


def load():
    df = pd.read_csv(CSV, encoding="utf-8-sig")
    df.columns = ["t", "d1", "d2", "d3", "d4", "x"]
    df["t"] = df.t / 1000.0
    return df


def events(flag, gap=20):
    idx = np.where(flag)[0]
    if len(idx) == 0:
        return []
    out, start, prev = [], idx[0], idx[0]
    for k in idx[1:]:
        if k - prev > gap:
            out.append((start, prev))
            start = k
        prev = k
    out.append((start, prev))
    return out


def run(df, th=TH):
    t = df.t.values
    dt = np.diff(t, prepend=t[0] - np.median(np.diff(t)))
    d = np.column_stack([df.d1, df.d2, df.d3, df.d4]).astype(float)
    dlp = d[0].copy()
    k = 0.0
    ff = np.zeros_like(d)
    on = np.zeros(len(t))
    for i in range(len(t)):
        dlp += (d[i] - dlp) * (1 - np.exp(-dt[i] / TAU_LP))
        hit = (abs(d[i, 0]) > th) or (abs(d[i, 1]) > th)
        k += ((K_MAX if hit else 0.0) - k) * (1 - np.exp(-dt[i] / TAU_K))
        ff[i] = np.clip(dlp * k, -LIM, LIM)
        on[i] = 1.0 if hit else 0.0
    return t, d, on, ff


if __name__ == "__main__":
    df = load()
    t = df.t.values
    dt = np.diff(t, prepend=t[0] - np.median(np.diff(t)))
    evt = events(((np.abs(df.d1) > 5) | (np.abs(df.d2) > 5)).values, gap=20)
    t_, d_, on_, ff_ = run(df)

    print("11/26 日志（110.6 s，19 次冲击）")
    print("  触发采样点 %d / %d = %.2f%% 占空" % (on_.sum(), len(on_), 100 * on_.mean()))
    print("  注入峰值 %.2f / %.2f / %.2f / %.2f N·m" % tuple(np.abs(ff_).max(axis=0)))
    rate = np.abs(np.diff(ff_, axis=0)).max() / (np.median(dt) * 1000)
    print("  注入最大变化率 %.3f N·m/ms -> 单周期(2ms)最大跳变 %.3f N·m" % (rate, rate * 2))
    hit = sum(1 for a, b in evt if (on_[a:b + 1] > 0.5).any())
    print("  19 次冲击命中 %d 次" % hit)

    pad = int(1.5 / np.median(dt))
    steady = np.ones(len(t), bool)
    for a, b in evt:
        steady[max(0, a - pad):min(len(t), b + pad)] = False
    print("  平稳段（%.0f s）触发 %.2f%%" % (steady.sum() * np.median(dt), 100 * on_[steady].mean()))
    print("  平稳段注入 rms %.4f N·m" % np.sqrt((ff_[steady] ** 2).mean()))

    print("\n另外两份日志上的判据检查")
    for nm, p, c1, c2, fsr in [
        ("10/23 1kHz", r"C:\Users\Lenovo\Ozone_DataSampling_26102344.csv",
         "((Balance_Chassis).LESO_X_hat_Data).d1", "((Balance_Chassis).LESO_X_hat_Data).d2", 1000.0),
        ("11/22 α扫描", r"D:\wheel_leg\UNI_0001_2026-11-26 11-22-39.csv",
         "Balance_Chassis.LESO_X_hat_Data.d1", "Balance_Chassis.LESO_X_hat_Data.d2", 42.2),
    ]:
        x = pd.read_csv(p, encoding="utf-8-sig")
        d1 = x[c1].to_numpy(float)
        d2 = x[c2].to_numpy(float)
        h = (np.abs(d1) > TH) | (np.abs(d2) > TH)
        print("  %-12s %6.1fs  |d1|max=%5.2f |d2|max=%5.2f  触发 %.2f%%"
              % (nm, len(d1) / fsr, np.abs(d1).max(), np.abs(d2).max(), 100 * h.mean()))
