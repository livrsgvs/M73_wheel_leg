"""滑窗主频 / 幅值随时间变化，看 α 切换处有没有跳变。"""
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont

P = r"D:\wheel_leg\UNI_0001_2026-11-26 11-06-30.csv"
OUT = r"D:\wheel_leg\ZLLC_2026_M63_HK\analysis\leso_gate\alpha_freq.png"
FONT = r"C:\Windows\Fonts\msyh.ttc"

df = pd.read_csv(P, encoding="utf-8-sig")
df.columns = ["t", "d1", "d2", "d3", "d4", "a", "TpL", "WTL", "TpR", "WTR", "L0", "x"]
df = df.iloc[1:].reset_index(drop=True)
t = df.t.values / 1000.0
t = t - t[0]
fs = 1.0 / np.median(np.diff(t))

WIN = 6.0      # s
HOP = 0.5
tc, fpk, apk, dpk = [], [], [], []
for t0 in np.arange(0, t[-1] - WIN, HOP):
    m = (t >= t0) & (t < t0 + WIN)
    x = df.TpR.values[m]
    x = x - x.mean()
    n = len(x)
    w = np.hanning(n)
    X = np.abs(np.fft.rfft(x * w)) * 2 / w.sum()
    f = np.fft.rfftfreq(n, 1 / fs)
    sel = (f > 0.4) & (f < 8)
    k = np.argmax(X[sel])
    tc.append(t0 + WIN / 2)
    fpk.append(f[sel][k])
    apk.append(X[sel][k])
    y = df.d1.values[m]
    y = y - y.mean()
    Y = np.abs(np.fft.rfft(y * w)) * 2 / w.sum()
    sel2 = (f > 0.4) & (f < 8)
    dpk.append(Y[sel2][np.argmax(Y[sel2])])

W, H = 1700, 780
img = Image.new("RGB", (W, H), "white")
dr = ImageDraw.Draw(img)
f_s = ImageFont.truetype(FONT, 15)
f_m = ImageFont.truetype(FONT, 18)


def panel(box, tmin, tmax, ymin, ymax, title):
    x0, y0, x1, y1 = box
    dr.rectangle(box, outline=(40, 40, 40))
    dr.text((x0 + 8, y0 + 4), title, font=f_m, fill=(20, 20, 20))
    for k in range(5):
        yy = y0 + (y1 - y0) * k / 4
        dr.line([(x0, yy), (x1, yy)], fill=(235, 235, 235))
        dr.text((x0 - 46, yy - 8), "%.2f" % (ymax - (ymax - ymin) * k / 4), font=f_s, fill=(110, 110, 110))
    for k in range(7):
        xx = x0 + (x1 - x0) * k / 6
        dr.line([(xx, y0), (xx, y1)], fill=(245, 245, 245))
        dr.text((xx - 12, y1 + 4), "%.0f" % (tmin + (tmax - tmin) * k / 6), font=f_s, fill=(110, 110, 110))
    for tb, nm in [(27.0, "α→0.5"), (50.1, "α→1.0")]:
        xx = x0 + (tb - tmin) / (tmax - tmin) * (x1 - x0)
        dr.line([(xx, y0), (xx, y1)], fill=(150, 60, 170), width=2)
        dr.text((xx + 4, y0 + 24), nm, font=f_s, fill=(150, 60, 170))


def plot(box, tmin, tmax, ymin, ymax, xs, ys, color, w=2):
    x0, y0, x1, y1 = box
    pts = []
    for xv, yv in zip(xs, ys):
        if xv < tmin or xv > tmax:
            continue
        px = x0 + (xv - tmin) / (tmax - tmin) * (x1 - x0)
        v = min(max(yv, ymin), ymax)
        py = y1 - (v - ymin) / (ymax - ymin) * (y1 - y0)
        pts.append((px, py))
    dr.line(pts, fill=color, width=w)


box = (95, 60, W - 60, 400)
panel(box, 0, t[-1], 0.3, 2.6, "1) Tp_R 的滑窗主频 [Hz]（窗 6 s，步 0.5 s）")
plot(box, 0, t[-1], 0.3, 2.6, tc, fpk, (200, 40, 40), 2)

box = (95, 440, W - 60, 740)
panel(box, 0, t[-1], 0.0, 0.5, "2) 该主频处的幅值：Tp_R（红）  d1（蓝）  [N·m]")
plot(box, 0, t[-1], 0.0, 0.5, tc, apk, (200, 40, 40), 2)
plot(box, 0, t[-1], 0.0, 0.5, tc, dpk, (40, 80, 200), 2)

dr.text((95, 16), "α 扫描：主振荡频率随 α 单调上移（0.79 → 1.08 → 1.23 Hz）", font=f_m, fill=(0, 0, 0))
img.save(OUT)
print("saved", OUT)
for i in range(0, len(tc), 4):
    print("  t=%5.1f  f=%5.2f Hz   ampTp=%.3f  ampd1=%.3f" % (tc[i], fpk[i], apk[i], dpk[i]))
