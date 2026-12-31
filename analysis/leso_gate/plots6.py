"""决定性图：|d| 随 α 的实测缩放 vs 两个假设的预测。"""
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont

P = r"D:\wheel_leg\UNI_0001_2026-11-26 11-06-30.csv"
OUT = r"D:\wheel_leg\ZLLC_2026_M63_HK\analysis\leso_gate\alpha_law.png"
FONT = r"C:\Windows\Fonts\msyh.ttc"

df = pd.read_csv(P, encoding="utf-8-sig")
df.columns = ["t", "d1", "d2", "d3", "d4", "a", "TpL", "WTL", "TpR", "WTR", "L0", "x"]
df = df.iloc[1:].reset_index(drop=True)
a = np.nan_to_num(df.a.values, nan=-1.0)
bnd = list(np.where(np.diff(a) != 0)[0] + 1)
segs, prev = [], 0
for b in bnd + [len(df)]:
    segs.append((prev, b - 1))
    prev = b

alphas, vals = [], []
for s, e in segs:
    sl = slice(s, e + 1)
    alphas.append(df.a.values[s + 1])
    vals.append([np.sqrt((df[k].values[sl] ** 2).mean()) for k in ["d1", "d2", "d3", "d4"]])
vals = np.array(vals)
norm = vals / vals[0]

W, H = 1500, 760
img = Image.new("RGB", (W, H), "white")
dr = ImageDraw.Draw(img)
f_s = ImageFont.truetype(FONT, 15)
f_m = ImageFont.truetype(FONT, 18)
f_L = ImageFont.truetype(FONT, 20)

x0, y0, x1, y1 = 120, 90, W - 90, 600
axmin, axmax, aymin, aymax = 0.0, 1.15, 0.0, 1.8
dr.rectangle([x0, y0, x1, y1], outline=(40, 40, 40))
for k in range(5):
    yy = y0 + (y1 - y0) * k / 4
    dr.line([(x0, yy), (x1, yy)], fill=(232, 232, 232))
    dr.text((x0 - 44, yy - 8), "%.2f" % (aymax - (aymax - aymin) * k / 4), font=f_s, fill=(110, 110, 110))
for k in range(6):
    xx = x0 + (x1 - x0) * k / 5
    dr.line([(xx, y0), (xx, y1)], fill=(245, 245, 245))
    dr.text((xx - 8, y1 + 6), "%.1f" % (axmin + (axmax - axmin) * k / 5), font=f_s, fill=(110, 110, 110))


def PX(a):
    return x0 + (a - axmin) / (axmax - axmin) * (x1 - x0)


def PY(v):
    return y1 - (v - aymin) / (aymax - aymin) * (y1 - y0)


# 预测曲线
for name, fn, col in [("1/(1+α)：真扰动 + 观测器看不到自己的补偿", lambda a: (1.2) / (1 + a) / 1.2, (30, 150, 70)),
                      ("1/(1-α)：自参考（会发散）", lambda a: 1.0 / (1 - a), (200, 40, 40))]:
    pts = []
    for aa in np.arange(0.0, 1.0, 0.01):
        v = fn(aa)
        if v > aymax:
            continue
        pts.append((PX(aa), PY(v)))
    dr.line(pts, fill=col, width=2)
    dr.text((PX(0.55) + 6, PY(fn(0.55)) - 26 if col[0] == 30 else PY(fn(0.55)) - 10), name, font=f_s, fill=col)

COL = [(200, 40, 40), (230, 130, 20), (40, 80, 200), (150, 60, 170)]
NM = ["d1", "d2", "d3", "d4"]
for k in range(4):
    pts = [(PX(alphas[i]), PY(norm[i, k])) for i in range(len(alphas))]
    dr.line(pts, fill=COL[k], width=3)
    for i in range(len(alphas)):
        px, py = PX(alphas[i]), PY(norm[i, k])
        dr.ellipse([px - 5, py - 5, px + 5, py + 5], fill=COL[k])
        dr.text((px + 8, py - 6), "%s %.2f" % (NM[k], norm[i, k]), font=f_s, fill=COL[k])

dr.text((120, 30), "α 扫描：|d| 归一化后的缩放律（同一段数据、同一台车、同一腿长 0.157 m）", font=f_L, fill=(0, 0, 0))
dr.text((120, 650), "绿线 = 观测器看不到自己补偿时的理论 1/(1+α)  —— d3/d4 实测 1 : 0.81 : 0.59，理论 1 : 0.80 : 0.60",
        font=f_m, fill=(30, 130, 60))
dr.text((120, 678), "红线 = 若 d 是“自己的力矩”应有的 1/(1−α)（α→1 发散）—— 实测完全反向，假设被排除",
        font=f_m, fill=(200, 40, 40))
img.save(OUT)
print("saved", OUT)
print("alphas", alphas)
print("norm\n", np.round(norm, 3))
