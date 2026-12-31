Add-Type -AssemblyName System.Drawing
$src = "D:\wheel_leg\ZLLC_2026_M63_HK\analysis\knn_contact\plotdata.txt"
$out = "D:\wheel_leg\ZLLC_2026_M63_HK\analysis\knn_contact\contact_overview.png"

$Acol = @(); $Amin = @(); $Amax = @(); $Athr = @()
$Pn = @(); $Pq = @()
$H = @()
foreach ($line in [System.IO.File]::ReadLines($src)) {
    if ($line.Length -lt 2) { continue }
    $p = $line.Split(' ')
    switch ($p[0]) {
        'A' { $Acol += [double]$p[1]; $Amin += [double]$p[2]; $Amax += [double]$p[3]; $Athr += [double]$p[4] }
        'P' {
            $Pn += $p[1]
            $v = @(); for ($i = 2; $i -lt $p.Length; $i++) { $v += [double]$p[$i] }
            $Pq += , $v
        }
        'H' { $h = @(); for ($i = 1; $i -lt $p.Length; $i++) { $h += [double]$p[$i] }; $H = $h }
    }
}
Write-Output ("A=" + $Acol.Count + " P=" + $Pn.Count + " H=" + $H.Count)

$bmp = New-Object System.Drawing.Bitmap 1620, 980
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.SmoothingMode = 'AntiAlias'
$g.Clear([System.Drawing.Color]::White)

$fS = New-Object System.Drawing.Font("Consolas", 9)
$fM = New-Object System.Drawing.Font("Consolas", 11)
$fT = New-Object System.Drawing.Font("Consolas", 13, [System.Drawing.FontStyle]::Bold)
$brT = [System.Drawing.Brushes]::Black
$brG = New-Object System.Drawing.SolidBrush ([System.Drawing.Color]::FromArgb(120,120,120))
$brR = New-Object System.Drawing.SolidBrush ([System.Drawing.Color]::FromArgb(200,50,40))
$brB = New-Object System.Drawing.SolidBrush ([System.Drawing.Color]::FromArgb(30,80,190))
$penGrid = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(232,232,232)), 1
$penAx = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(70,70,70)), 1
$penBar = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(160,160,160)), 1
$penRed = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(200,50,40)), 1
$penGrn = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(15,135,65)), 2

$ax0 = 95; $ax1 = 1580; $ay0 = 62; $ay1 = 470
$tmax = 127.4; $dmin = -220.0; $dmax = 90.0
function MX([double]$t) { $script:ax0 + $t / $script:tmax * ($script:ax1 - $script:ax0) }
function MY([double]$d) { $script:ay1 - ($d - $script:dmin) / ($script:dmax - $script:dmin) * ($script:ay1 - $script:ay0) }

for ($d = -200; $d -le 80; $d += 20) {
    $y = MY $d
    $g.DrawLine($penGrid, $ax0, $y, $ax1, $y)
    $g.DrawString(("{0,4}" -f $d), $fS, $brG, 55, ($y - 7))
}
for ($t = 0; $t -le 120; $t += 10) {
    $x = MX $t
    $g.DrawLine($penGrid, $x, $ay0, $x, $ay1)
    $g.DrawString("$t", $fS, $brG, ($x - 6), ($ay1 + 4))
}
$g.DrawLine($penAx, $ax0, $ay0, $ax0, $ay1)
$g.DrawLine($penAx, $ax0, $ay1, $ax1, $ay1)
$g.DrawString("A   D = Target_L0 - L0 [mm],  raw 500 Hz, min/max per 80 ms column", $fT, $brT, $ax0, 18)
$g.DrawString("t [s]", $fM, $brT, ($ax1 - 45), ($ay1 + 22))
$g.DrawString("D [mm]", $fM, $brT, 8, 30)

foreach ($bd in @(@(0.0, '150'), @(34.5, '225'), @(69.5, '350'))) {
    $x0 = MX $bd[0]
    $g.DrawLine((New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(215,215,250)), 1), $x0, $ay0, $x0, $ay1)
    $g.DrawString(("Target=" + $bd[1] + "mm"), $fS, $brB, ($x0 + 5), ($ay0 + 4))
}

$colW = ($ax1 - $ax0) / 1600.0
for ($i = 0; $i -lt $Acol.Count; $i++) {
    $x = $ax0 + $Acol[$i] * $colW + $colW * 0.5
    $ythr = MY $Athr[$i]
    if ($Amax[$i] -gt $Athr[$i]) { $g.DrawLine($penBar, $x, (MY $Amax[$i]), $x, $ythr) }
    if ($Amin[$i] -lt $Athr[$i]) { $g.DrawLine($penRed, $x, [math]::Min($ythr, (MY $Amax[$i])), $x, (MY $Amin[$i])) }
}
$prevx = -1; $prevy = 0
for ($i = 0; $i -lt $Acol.Count; $i++) {
    $x = $ax0 + $Acol[$i] * $colW + $colW * 0.5
    $y = MY $Athr[$i]
    if ($prevx -ge 0) { $g.DrawLine($penGrn, $prevx, $prevy, $x, $y) }
    $prevx = $x; $prevy = $y
}
$g.DrawString("green = D_thr(L) = 0.087*L - 40", $fM, $penGrn.Brush, ($ax0 + 8), ($ay0 + 24))
$g.DrawString("red = samples below D_thr (leg extended past the free-length baseline)", $fS, $brR, ($ax0 + 8), ($ay0 + 44))

$bx0 = 95; $bx1 = 800; $by0 = 560; $by1 = 930
function BMY([double]$d) { $script:by1 - ($d - $script:dmin) / ($script:dmax - $script:dmin) * ($script:by1 - $script:by0) }
for ($d = -200; $d -le 80; $d += 20) {
    $y = BMY $d
    $g.DrawLine($penGrid, $bx0, $y, $bx1, $y)
    $g.DrawString(("{0,4}" -f $d), $fS, $brG, 55, ($y - 7))
}
$g.DrawLine($penAx, $bx0, $by0, $bx0, $by1)
$g.DrawLine($penAx, $bx0, $by1, $bx1, $by1)
$g.DrawString("B   D distribution per leg length (1/5/25/50/75/95/99 pct)", $fT, $brT, $bx0, 522)
$g.DrawString("Target_L0 [mm]", $fM, $brT, ($bx1 - 105), ($by1 + 22))
$g.DrawString("blue = quiet/ground     red = lifted", $fS, $brG, ($bx0 + 8), ($by0 - 18))

$slot = ($bx1 - $bx0) / 3.0
for ($i = 0; $i -lt $Pn.Count; $i++) {
    $v = $Pq[$i]
    $cxL = $bx0 + $slot * $i + $slot * 0.30
    $cxR = $bx0 + $slot * $i + $slot * 0.56
    $q = @($v[1], $v[2], $v[3], $v[4], $v[5], $v[6], $v[7])
    $qa = @($v[8], $v[9], $v[10], $v[11], $v[12], $v[13], $v[14])
    $g.DrawLine($penAx, $cxL, (BMY $q[0]), $cxL, (BMY $q[6]))
    $g.DrawRectangle($penAx, ($cxL - 9), (BMY $q[4]), 18, ([math]::Abs((BMY $q[2]) - (BMY $q[4]))))
    $g.DrawLine($penAx, ($cxL - 12), (BMY $q[3]), ($cxL + 12), (BMY $q[3]))
    if ($v[15] -gt 0.5) {
        $g.DrawLine($penRed, $cxR, (BMY $qa[0]), $cxR, (BMY $qa[6]))
        $g.DrawRectangle($penRed, ($cxR - 9), (BMY $qa[4]), 18, ([math]::Abs((BMY $qa[2]) - (BMY $qa[4]))))
        $g.DrawLine($penRed, ($cxR - 12), (BMY $qa[3]), ($cxR + 12), (BMY $qa[3]))
    }
    $thrD = 0.087 * $v[0] - 40.0
    $g.DrawLine($penGrn, ($bx0 + $slot * $i + $slot * 0.10), (BMY $thrD), ($bx0 + $slot * $i + $slot * 0.90), (BMY $thrD))
    $g.DrawString($Pn[$i], $fM, $brT, ($bx0 + $slot * $i + $slot * 0.28), ($by1 + 4))
}

$cx0 = 900; $cx1 = 1580; $cy0 = 560; $cy1 = 900
$hb = 2.0; $hlo = -30.0
$hmax = ($H | Measure-Object -Maximum).Maximum
$g.DrawString("C   histogram of D at Target_L0 = 350 mm", $fT, $brT, $cx0, 522)
$g.DrawString("air (-26..-20) vs ground (+4..+14); empty valley -> threshold at -8", $fS, $brG, ($cx0 + 8), 546)
for ($i = 0; $i -lt $H.Count; $i++) {
    $v0 = $hlo + $i * $hb
    $x0 = $cx0 + [double]$i / $H.Count * ($cx1 - $cx0)
    $x1 = $cx0 + [double]($i + 1) / $H.Count * ($cx1 - $cx0) - 2
    $hh = $H[$i] / $hmax * ($cy1 - $cy0 - 40)
    if ($hh -le 0) { continue }
    $col = if ($v0 -lt -20) { $brR } elseif ($v0 -lt 0) { $brG } else { $brB }
    $g.FillRectangle($col, $x0, ($cy1 - $hh), ([math]::Max($x1 - $x0, 2)), $hh)
}
$g.DrawLine($penAx, $cx0, $cy1, $cx1, $cy1)
for ($v = -30; $v -le 44; $v += 10) {
    $x = $cx0 + ($v - $hlo) / ($H.Count * $hb) * ($cx1 - $cx0)
    $g.DrawString("$v", $fS, $brG, ($x - 8), ($cy1 + 4))
}
$g.DrawString("D [mm]", $fM, $brT, ($cx1 - 60), ($cy1 + 22))

$bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
Write-Output ("saved " + $out + "  " + (Get-Item $out).Length + " bytes")
