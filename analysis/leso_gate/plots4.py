"""看 α 扫描这段到底发生了什么。"""
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont

P = r"D:\wheel_leg\UNI_0001_2026-11-26 11-06-30.csv"
OUT = r"D:\wheel_leg\ZLLC_2026_M63_HK\analysis\leso_gate\alpha_overview.png"
FONT = r"C:\Windows\Fonts\msyh.ttc"

df = pd.read_csv(P, encoding="utf-8-sig")
df.columns = ["t", "d1", "d2", "d3", "d4", "a", "TpL", "WTL", "TpR", "WTR", "L0", "x"]
df = df.iloc[1:].reset_index(drop=True)
t = df.t.values / 1000.0
t = t - t[0]

# 段边界
a = np.nan_to_num(df.a.values, nan=-1.0)
bnd = [0] + list(np.where(np.diff(a) != 0)[0] + 1) + [len(df)]

W, H = 1800, 1250
img = Image.new("RGB", (W, H), "white")
dr = ImageDraw.Draw(img)
f_s = ImageFont.truetype(FONT, 15)
f_m = ImageFont.truetype(FONT, 18)
COL = [(150, 60, 170), (200, 40, 40), (40, 80, 200), (30, 150, 70)]


def panel(box, tmin, tmax, ymin, ymax, title):
    x0, y0, x1, y1 = box
    dr.rectangle(box, outline=(40, 40, 40))
    dr.text((x0 + 8, y0 + 4), title, font=f_m, fill=(20, 20, 20))
    for k in range(5):
        yy = y0 + (y1 - y0) * k / 4
        dr.line([(x0, yy), (x1, yy)], fill=(235, 235, 235))
        dr.text((x0 - 48, yy - 8), "%.1f" % (ymax - (ymax - ymin) * k / 4), font=f_s, fill=(110, 110, 110))
    for k in range(7):
        xx = x0 + (x1 - x0) * k / 6
        dr.line([(xx, y0), (xx, y1)], fill=(245, 245, 245))
        dr.text((xx - 12, y1 + 4), "%.0f" % (tmin + (tmax - tmin) * k / 6), font=f_s, fill=(110, 110, 110))
    for i in range(len(bnd) - 1):
        xx = x0 + (t[bnd[i]] - tmin) / (tmax - tmin) * (x1 - x0)
        if tmin <= t[bnd[i]] <= tmax:
            dr.line([(xx, y0), (xx, y1)], fill=COL[i % 4], width=2)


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
    if len(pts) > 1:
        dr.line(pts, fill=color, width=w)


T0, T1 = 0, t[-1]
box = (95, 60, W - 60, 300)
panel(box, T0, T1, -1.5, 1.0, "1) d1(蓝) d2(红) — 紫/红/蓝竖线 = α 切到 0.2 / 0.5 / 1.0")
plot(box, T0, T1, -1.5, 1.0, df.d1.values, (40, 80, 200), 1)
plot(box, T0, T1, -1.5, 1.0, df.d2.values, (200, 40, 40), 1)

box = (95, 340, W - 60, 580)
panel(box, T0, T1, -1.3, 0.5, "2) d3(蓝) d4(红)")
plot(box, T0, T1, -1.3, 0.5, df.d3.values, (40, 80, 200), 1)
plot(box, T0, T1, -1.3, 0.5, df.d4.values, (200, 40, 40), 1)

box = (95, 620, W - 60, 860)
panel(box, T0, T1, -3.5, 2.5, "3) Tp_R(红) Tp_L(蓝)  [N·m]")
plot(box, T0, T1, -3.5, 2.5, df.TpR.values, (200, 40, 40), 1)
plot(box, T0, T1, -3.5, 2.5, df.TpL.values, (40, 80, 200), 1)

box = (95, 900, W - 60, 1140)
panel(box, T0, T1, -1.1, 0.7, "4) WTR(红) WTL(蓝)  [N·m]")
plot(box, T0, T1, -1.1, 0.7, df.WTR.values, (200, 40, 40), 1)
plot(box, T0, T1, -1.1, 0.7, df.WTL.values, (40, 80, 200), 1)

for i in range(len(bnd) - 1):
    xx = t[bnd[i]]
    dr.text((95 + (xx / T1) * (W - 155) + 6, 40), "α=%s" % df.a.values[bnd[i] + 1], font=f_m,
            fill=COL[i % 4])

dr.text((95, 14), "α 扫描实验  UNI_0001_2026-11-26 11-06-30.csv  L0≈0.157 m  ~24 ms/点",
        font=f_m, fill=(0, 0, 0))
img.save(OUT)
print("saved", OUT, "duration", t[-1], "n", len(df))
print("bnd idx", bnd, "times", [round(t[b], 1) for b in bnd])
