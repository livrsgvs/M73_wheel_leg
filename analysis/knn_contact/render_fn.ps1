Add-Type -AssemblyName System.Drawing
$src = "D:\wheel_leg\ZLLC_2026_M63_HK\analysis\knn_contact\fndata.txt"
$out = "D:\wheel_leg\ZLLC_2026_M63_HK\analysis\knn_contact\fn_vs_leg.png"

$Ac = @(); $Amn = @(); $Amx = @(); $Athr = @(); $Anw = @()
$Dc = @(); $Dmn = @(); $Dmx = @()
foreach ($line in [System.IO.File]::ReadLines($src)) {
    $p = $line.Split(' ')
    switch ($p[0]) {
        'A' { $Ac += [double]$p[1]; $Amn += [double]$p[2]; $Amx += [double]$p[3]; $Athr += [double]$p[4]; $Anw += [double]$p[5] }
        'D' { $Dc += [double]$p[1]; $Dmn += [double]$p[2]; $Dmx += [double]$p[3] }
    }
}
$bmp = New-Object System.Drawing.Bitmap 1620, 860
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.SmoothingMode = 'AntiAlias'
$g.Clear([System.Drawing.Color]::White)
$fS = New-Object System.Drawing.Font("Consolas", 9)
$fM = New-Object System.Drawing.Font("Consolas", 11)
$fT = New-Object System.Drawing.Font("Consolas", 13, [System.Drawing.FontStyle]::Bold)
$brT = [System.Drawing.Brushes]::Black
$brG = New-Object System.Drawing.SolidBrush ([System.Drawing.Color]::FromArgb(120,120,120))
$penGrid = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(232,232,232)), 1
$penAx = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(70,70,70)), 1
$penFN = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(40,40,40)), 1
$penThr = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(15,150,70)), 2
$pen65 = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(30,90,200)), 2
$penD = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(190,110,20)), 1

$ax0 = 95; $ax1 = 1585; $tmax = 146.0
$ay0 = 62; $ay1 = 430; $fmin = -100.0; $fmax = 240.0
$by0 = 505; $by1 = 825; $dmin = -220.0; $dmax = 110.0
function MX([double]$t) { $script:ax0 + $t / $script:tmax * ($script:ax1 - $script:ax0) }
function FY([double]$v) { $script:ay1 - ($v - $script:fmin) / ($script:fmax - $script:fmin) * ($script:ay1 - $script:ay0) }
function DY([double]$v) { $script:by1 - ($v - $script:dmin) / ($script:dmax - $script:dmin) * ($script:by1 - $script:by0) }

# --- panel A : FN
for ($v = -100; $v -le 240; $v += 40) {
    $y = FY $v; $g.DrawLine($penGrid, $ax0, $y, $ax1, $y)
    $g.DrawString(("{0,4}" -f $v), $fS, $brG, 55, ($y - 7))
}
for ($t = 0; $t -le 140; $t += 10) {
    $x = MX $t; $g.DrawLine($penGrid, $x, $ay0, $x, $ay1); $g.DrawString("$t", $fS, $brG, ($x - 6), ($ay1 + 4))
}
$g.DrawLine($penAx, $ax0, $ay0, $ax0, $ay1); $g.DrawLine($penAx, $ax0, $ay1, $ax1, $ay1)
$g.DrawString("A   FN (left leg, 30 ms moving average)   raw 500 Hz, min/max per 90 ms column", $fT, $brT, $ax0, 18)
$g.DrawString("FN [N]", $fM, $brT, 8, 30)
$g.DrawString("t [s]", $fM, $brT, ($ax1 - 45), ($ay1 + 22))
foreach ($bd in @(@(0.0,'167'), @(33.8,'211'), @(62.7,'350'))) {
    $x0 = MX $bd[0]
    $g.DrawLine((New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(215,215,250)), 1), $x0, $ay0, $x0, $ay1)
    $g.DrawString(("L=" + $bd[1] + "mm"), $fS, $pen65.Brush, ($x0 + 5), ($ay0 + 4))
}
$cw = ($ax1 - $ax0) / 1600.0
for ($i = 0; $i -lt $Ac.Count; $i++) {
    $x = $ax0 + $Ac[$i] * $cw + $cw * 0.5
    $g.DrawLine($penFN, $x, (FY $Amn[$i]), $x, (FY $Amx[$i]))
}
$px = -1; $py = 0
for ($i = 0; $i -lt $Ac.Count; $i++) {
    $x = $ax0 + $Ac[$i] * $cw + $cw * 0.5; $y = FY $Athr[$i]
    if ($px -ge 0) { $g.DrawLine($penThr, $px, $py, $x, $y) }
    $px = $x; $py = $y
}
$g.DrawLine($pen65, $ax0, (FY 65), $ax1, (FY 65))
$g.DrawString("green = shipped thr 5+100*(L-0.115)  ->  10 / 15 / 29 N", $fM, $penThr.Brush, ($ax0 + 8), ($ay0 + 26))
$g.DrawString("blue  = 65 N constant", $fM, $pen65.Brush, ($ax0 + 8), ($ay0 + 46))

# --- panel B : D
for ($v = -220; $v -le 110; $v += 40) {
    $y = DY $v; $g.DrawLine($penGrid, $ax0, $y, $ax1, $y)
    $g.DrawString(("{0,4}" -f $v), $fS, $brG, 55, ($y - 7))
}
for ($t = 0; $t -le 140; $t += 10) {
    $x = MX $t; $g.DrawLine($penGrid, $x, $by0, $x, $by1); $g.DrawString("$t", $fS, $brG, ($x - 6), ($by1 + 4))
}
$g.DrawLine($penAx, $ax0, $by0, $ax0, $by1); $g.DrawLine($penAx, $ax0, $by1, $ax1, $by1)
$g.DrawString("B   D = Target_L0 - L0   (negative = leg extended = nothing holding it)", $fT, $brT, $ax0, 462)
$g.DrawString("D [mm]", $fM, $brT, 8, 474)
for ($i = 0; $i -lt $Dc.Count; $i++) {
    $x = $ax0 + $Dc[$i] * $cw + $cw * 0.5
    $g.DrawLine($penD, $x, (DY $Dmn[$i]), $x, (DY $Dmx[$i]))
}
$g.DrawLine($penGrid, $ax0, (DY 0), $ax1, (DY 0))
$bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
Write-Output ("saved " + $out + "  " + (Get-Item $out).Length)
