"""α 切 1.0 后起振的放大图：Tp 打爆，但 d 很小。"""
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont

P = r"D:\wheel_leg\UNI_0001_2026-11-26 11-22-39.csv"
OUT = r"D:\wheel_leg\ZLLC_2026_M63_HK\analysis\leso_gate\alpha1_burst.png"
FONT = r"C:\Windows\Fonts\msyh.ttc"

df = pd.read_csv(P, encoding="utf-8-sig")
df.columns = ["t", "d1", "d2", "d3", "d4", "a", "TpL", "WTL", "TpR", "WTR", "L0", "x"]
df = df.iloc[1:].reset_index(drop=True)
t = df.t.values / 1000.0
t = t - t[0]

W, H = 1700, 900
img = Image.new("RGB", (W, H), "white")
dr = ImageDraw.Draw(img)
f_s = ImageFont.truetype(FONT, 15)
f_m = ImageFont.truetype(FONT, 18)


def frame(box, tmin, tmax, ymin, ymax, title, tcol=False):
    x0, y0, x1, y1 = box
    dr.rectangle(box, outline=(40, 40, 40))
    dr.text((x0 + 8, y0 + 4), title, font=f_m, fill=(20, 20, 20))
    for k in range(5):
        yy = y0 + (y1 - y0) * k / 4
        dr.line([(x0, yy), (x1, yy)], fill=(234, 234, 234))
        dr.text((x0 - 48, yy - 8), "%.1f" % (ymax - (ymax - ymin) * k / 4), font=f_s, fill=(110, 110, 110))
    for k in range(7):
        xx = x0 + (x1 - x0) * k / 6
        dr.line([(xx, y0), (xx, y1)], fill=(246, 246, 246))
        dr.text((xx - 12, y1 + 4), "%.0f" % (tmin + (tmax - tmin) * k / 6), font=f_s, fill=(110, 110, 110))
    if tcol:
        xx = x0 + (91.6 - tmin) / (tmax - tmin) * (x1 - x0)
        dr.line([(xx, y0), (xx, y1)], fill=(150, 60, 170), width=2)
        dr.text((xx + 4, y0 + 24), "α→1.0", font=f_s, fill=(150, 60, 170))


def plot(box, tmin, tmax, ymin, ymax, s, color, w=1):
    x0, y0, x1, y1 = box
    pts = []
    for i in range(len(t)):
        if t[i] < tmin or t[i] > tmax:
            continue
        x = x0 + (t[i] - tmin) / (tmax - tmin) * (x1 - x0)
        v = min(max(s[i], ymin), ymax)
        yv = y1 - (v - ymin) / (ymax - ymin) * (y1 - y0)
        pts.append((x, yv))
    dr.line(pts, fill=color, width=w)


T0, T1 = 86, 106
box = (110, 60, W - 60, 380)
frame(box, T0, T1, -50, 50, "1) 腿力矩 Tp_R / Tp_L  [N·m]   —— 峰值 ±47.7，关节全程饱和", tcol=True)
plot(box, T0, T1, -50, 50, df.TpR.values, (200, 40, 40), 1)
plot(box, T0, T1, -50, 50, df.TpL.values, (40, 80, 200), 1)

box = (110, 430, W - 60, 700)
frame(box, T0, T1, -5, 5, "2) 同一时段的 d1 / d2  [N·m]   —— 只有 ±1.7，占力矩不到 10%", tcol=True)
plot(box, T0, T1, -5, 5, df.d1.values, (40, 80, 200), 1)
plot(box, T0, T1, -5, 5, df.d2.values, (200, 40, 40), 1)

box = (110, 730, W - 60, 870)
frame(box, T0, T1, -5.2, 5.2, "3) 轮力矩 WTR / WTL  [N·m]   —— 全程顶在 ±4.9 限幅", tcol=True)
plot(box, T0, T1, -5.2, 5.2, df.WTR.values, (200, 40, 40), 1)
plot(box, T0, T1, -5.2, 5.2, df.WTL.values, (40, 80, 200), 1)

dr.text((110, 22), "α→1.0：1.4 s 后 8~12 Hz 自激起振，持续 6 s，靠关节/轮限幅收敛回来",
        font=f_m, fill=(0, 0, 0))
img.save(OUT)
print("saved", OUT)
