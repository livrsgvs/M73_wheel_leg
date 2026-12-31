"""d1 是否就是 Tp_R 经过观测器 d 状态那一阶滞后(极点 0.98, tau=100 ms)的副本？"""
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont

P = r"C:\Users\Lenovo\Ozone_DataSampling_26102344.csv"
OUT = r"D:\wheel_leg\ZLLC_2026_M63_HK\analysis\leso_gate\lag.png"
FONT = r"C:\Windows\Fonts\msyh.ttc"

df = pd.read_csv(P)
t = df["Time"].to_numpy(float)
t = t - t[0]
d1 = df["((Balance_Chassis).LESO_X_hat_Data).d1"].to_numpy(float)
TpR = df["((Balance_Chassis).Right_Leg).Tp"].to_numpy(float)
fs = 1000.0


def lpf_analog(x, tau):
    """零阶保持离散化的一阶低通，alpha = 1-exp(-dt/tau)"""
    a = 1 - np.exp(-1.0 / (fs * tau))
    y = np.empty_like(x)
    s = x[0]
    for i in range(len(x)):
        s += (x[i] - s) * a
        y[i] = s
    return y


best = None
for tau in [0.03, 0.05, 0.08, 0.10, 0.12, 0.15, 0.20, 0.30]:
    for sig in [1]:
        y = lpf_analog(TpR, tau)
        A = np.vstack([y, np.ones_like(y)]).T
        k, c = np.linalg.lstsq(A, d1, rcond=None)[0]
        r = np.corrcoef(y, d1)[0, 1]
        res = d1 - (k * y + c)
        print("tau=%4.0f ms  gain=%+6.3f  offset=%+6.3f  R=%.4f  R2=%.3f  残差 rms=%.3f (d1 rms=%.3f)"
              % (1000 * tau, k, c, r, r * r, res.std(), d1.std()))
        if best is None or r * r > best[0]:
            best = (r * r, tau, k, c)

r2, tau, k, c = best
print("\n最佳: tau=%.0f ms, d1 = %.3f*LPF(TpR) %+.3f, R2=%.3f" % (1000 * tau, k, c, r2))

y = k * lpf_analog(TpR, tau) + c

W, H = 1700, 620
img = Image.new("RGB", (W, H), "white")
dr = ImageDraw.Draw(img)
f_s = ImageFont.truetype(FONT, 15)
f_m = ImageFont.truetype(FONT, 17)
RED, BLUE, GREEN = (200, 40, 40), (40, 80, 200), (20, 150, 70)

x0, y0, x1, y1 = 90, 70, W - 90, 520
tmin, tmax, ymin, ymax = 7.0, 11.0, -2.6, 1.0
dr.rectangle([x0, y0, x1, y1], outline=(40, 40, 40))
for kk in range(5):
    yy = y0 + (y1 - y0) * kk / 4
    dr.line([(x0, yy), (x1, yy)], fill=(235, 235, 235))
    dr.text((x0 - 46, yy - 8), "%.1f" % (ymax - (ymax - ymin) * kk / 4), font=f_s, fill=(120, 120, 120))
for kk in range(5):
    xx = x0 + (x1 - x0) * kk / 4
    dr.line([(xx, y0), (xx, y1)], fill=(245, 245, 245))
    dr.text((xx - 14, y1 + 4), "%.2f" % (tmin + (tmax - tmin) * kk / 4), font=f_s, fill=(120, 120, 120))


def plot(s, color, w):
    pts = []
    for i in range(len(t)):
        if t[i] < tmin or t[i] > tmax:
            continue
        x = x0 + (t[i] - tmin) / (tmax - tmin) * (x1 - x0)
        v = min(max(s[i], ymin), ymax)
        yv = y1 - (v - ymin) / (ymax - ymin) * (y1 - y0)
        pts.append((x, yv))
    dr.line(pts, fill=color, width=w)


plot(d1, BLUE, 3)
plot(TpR, (240, 195, 195), 2)
plot(y, GREEN, 2)

dr.text((x0 + 10, y0 + 6), "d1（蓝，粗）   Tp_R（浅红，细）   %.2f*LPF(Tp_R, tau=%.0fms)+%.2f（绿）" % (k, 1000 * tau, c),
        font=f_m, fill=(20, 20, 20))
dr.text((x0 + 10, y0 + 32), "R2 = %.3f —— d1 方差有 %.0f%% 可以用「自己的力矩 + 一阶滞后」解释" % (r2, 100 * r2),
        font=f_s, fill=(90, 90, 90))
dr.text((90, 26), "拟合：d1 = k·LPF(Tp_R, tau) + c    （tau 扫描 30~300 ms 取最优）", font=f_m, fill=(0, 0, 0))
img.save(OUT)
print("saved", OUT)

