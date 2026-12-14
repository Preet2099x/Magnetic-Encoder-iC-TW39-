# Live view of what the STM32 reads from the iC-TW39 over SPI3, via the ST-Link.
# No serial cable needed: it reads the firmware's dbg_* variables from RAM.
#
# Usage:
#   powershell -NoProfile -ExecutionPolicy Bypass -File "<project>\tools\read_encoder.ps1"
#   ... -Count 3        read 3 times then stop (default: run until Ctrl+C)
#   ... -Interval 0.5   seconds between reads
#   ... -ResetRev       clear the per-revolution stats first (do this once the motor is at speed)
#   ... -Rpm            RPM-only view: one short line per read
#   ... -CalClock       measure the board's real CPU clock against the PC clock (~2 min)
#                       and load it into the running firmware (lost on reset/flash)
param(
    [int]$Count = 0,
    [double]$Interval = 1.0,
    [switch]$ResetRev,
    [switch]$Rpm,
    [switch]$CalClock,
    [int]$CalSeconds = 120
)

$ide  = 'C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins'
$prog = (Get-ChildItem "$ide\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer*\tools\bin\STM32_Programmer_CLI.exe" | Select-Object -First 1).FullName
$nm   = (Get-ChildItem "$ide\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32*\tools\bin\arm-none-eabi-nm.exe" | Select-Object -First 1).FullName

# Use the NEWEST build: the CubeIDE one (Debug\ or Release\) or tools\MagneticEncoder.elf.
# (Variable addresses change with every build, so this must be the ELF that is flashed.)
$proj = Split-Path $PSScriptRoot -Parent
$elf  = @("$proj\Debug\MagneticEncoder.elf", "$proj\Release\MagneticEncoder.elf", "$PSScriptRoot\MagneticEncoder.elf") |
        Where-Object { Test-Path $_ } | Sort-Object { (Get-Item $_).LastWriteTime } -Descending | Select-Object -First 1
if (-not ($prog -and $nm -and $elf)) { Write-Error 'Missing STM32_Programmer_CLI, arm-none-eabi-nm or a MagneticEncoder.elf'; exit 1 }
Write-Host "Using firmware symbols from: $elf" -ForegroundColor DarkGray

$sym = @{}
& $nm $elf | ForEach-Object { if ($_ -match '^([0-9a-f]{8}) [BbDd] (dbg_\w+)$') { $sym[$Matches[2]] = [Convert]::ToUInt32($Matches[1], 16) } }
if ($sym.Count -eq 0) { Write-Error 'No dbg_* symbols found in the ELF'; exit 1 }
# Group neighbouring variables into short reads (big buffers can sit between them).
$ranges = @()
foreach ($a in ($sym.Values | Sort-Object)) {
    if ($ranges.Count -gt 0 -and ($a - $ranges[-1].End) -le 256) { $ranges[-1].End = [uint32]($a + 4) }
    else { $ranges += [pscustomobject]@{ Start = [uint32]$a; End = [uint32]($a + 4) } }
}

function Get-Words {
    $cli = @('-c','port=SWD','mode=HOTPLUG')
    foreach ($r in $ranges) { $cli += @('-r32', ('0x{0:X8}' -f $r.Start), [int]($r.End - $r.Start)) }
    if ($hasAbz) { $cli += @('-r32','0x40000024','4','-r32','0x48000010','4','-r32','0x48000810','4') }
    $out = & $prog @cli 2>&1
    $script:lastOut = $out
    $mem = @{}
    foreach ($line in $out) {
        if ($line -match '^0x([0-9A-Fa-f]{8}) :\s+(.*)$') {
            $a = [Convert]::ToUInt32($Matches[1], 16)
            foreach ($w in ($Matches[2].Trim() -split '\s+')) { $mem[$a] = [Convert]::ToUInt32($w, 16); $a += 4 }
        }
    }
    return $mem
}
function V($mem, $name) { $mem[[uint32]$sym[$name]] }
function S32($x) { if ([uint32]$x -ge 2147483648) { [int64]$x - 4294967296 } else { [int64]$x } }   # unsigned word -> signed

$hasAbz = $sym.ContainsKey('dbg_z_count') -and -not $sym.ContainsKey('dbg_abz_count')   # ABZ readout only if the firmware has ABZ
if ($ResetRev -and $sym.ContainsKey('dbg_rev_reset')) {
    & $prog -c port=SWD mode=HOTPLUG -w32 ('0x{0:X8}' -f $sym['dbg_rev_reset']) 1 2>&1 | Out-Null
    if ($sym.ContainsKey('dbg_spi_rpm_reset')) { & $prog -c port=SWD mode=HOTPLUG -w32 ('0x{0:X8}' -f $sym['dbg_spi_rpm_reset']) 1 2>&1 | Out-Null }
    Write-Host 'Per-revolution stats cleared.' -ForegroundColor DarkGray
    Start-Sleep -Milliseconds 300
}
if ($CalClock) {
    # The board has no crystal. Read the CPU cycle counter (DWT_CYCCNT) many times while
    # timing each read with the PC clock, then fit a straight line: slope = real CPU Hz.
    Write-Host "Measuring the CPU clock for $CalSeconds s, keep the board connected..." -ForegroundColor Yellow
    $sw = [Diagnostics.Stopwatch]::StartNew(); $t = New-Object System.Collections.Generic.List[double]; $c = New-Object System.Collections.Generic.List[double]
    $prevV = $null; $wraps = 0
    while ($sw.Elapsed.TotalSeconds -lt $CalSeconds) {
        $t0 = $sw.Elapsed.TotalSeconds
        $o = & $prog -c port=SWD mode=HOTPLUG -r32 0xE0001004 1 2>&1 | Select-String '^0xE0001004'
        $t1 = $sw.Elapsed.TotalSeconds
        if (-not $o) { continue }
        $v = [Convert]::ToUInt32(($o.Line -split ':')[1].Trim(), 16)
        if ($null -ne $prevV -and $v -lt $prevV) { $wraps++ }
        $prevV = $v; $t.Add(($t0 + $t1) / 2); $c.Add([double]$v + $wraps * 4294967296.0)
    }
    $k = $t.Count; $mt = ($t | Measure-Object -Average).Average; $mc = ($c | Measure-Object -Average).Average
    $sxy = 0.0; $sxx = 0.0
    for ($i = 0; $i -lt $k; $i++) { $sxy += ($t[$i] - $mt) * ($c[$i] - $mc); $sxx += ($t[$i] - $mt) * ($t[$i] - $mt) }
    $hz = $sxy / $sxx
    $res = 0.0; for ($i = 0; $i -lt $k; $i++) { $r = $c[$i] - ($mc + $hz * ($t[$i] - $mt)); $res += $r * $r }
    $unc = [math]::Sqrt($res / ($k - 2) / $sxx) / $hz * 1e6
    $nom = 170e6; $m0 = Get-Words; if ($m0.Count -gt 0 -and $sym.ContainsKey('dbg_sysclk')) { $nom = [double](V $m0 'dbg_sysclk') }
    $ppm = ($hz / $nom - 1) * 1e6
    Write-Host ('Real CPU clock = {0:F0} Hz  ({1:+0;-0} ppm vs nominal, +-{2:F0} ppm, {3} reads)' -f $hz, $ppm, $unc, $k) -ForegroundColor Green
    if ($sym.ContainsKey('dbg_clk_hz')) {
        & $prog -c port=SWD mode=HOTPLUG -w32 ('0x{0:X8}' -f $sym['dbg_clk_hz']) ('0x{0:X8}' -f [uint32][math]::Round($hz)) 2>&1 | Out-Null
        Write-Host ('Loaded into the firmware. To make it permanent: #define CLK_CAL_PPM ({0:F0}) in main.c' -f $ppm) -ForegroundColor Green
    }
    if ($Count -eq 0 -and -not $Rpm) { exit 0 }
}
$n = 0
$prevCnt = $null
$prevE = $null
$prev3 = $null
$prevTravel = 0
while ($true) {
    $m = Get-Words
    if ($m.Count -eq 0) {
        Write-Host 'Could not read the chip (is the ST-Link connected / board powered / CubeIDE closed?)' -ForegroundColor Red
        $script:lastOut | Select-Object -Last 6 | ForEach-Object { Write-Host "    $_" -ForegroundColor DarkGray }
    } elseif ($Rpm -and $sym.ContainsKey('dbg_abz_rpm_avg_x1000')) {
        $ra = (S32 (V $m 'dbg_abz_rpm_avg_x1000')) / 1000.0; $rl = (S32 (V $m 'dbg_abz_rpm_rev_x1000')) / 1000.0
        $rv = (S32 (V $m 'dbg_abz_rpm_live_x1000')) / 1000.0
        $rn = V $m 'dbg_rev_n'; $ex = V $m 'dbg_rev_exact'
        $ok = ($rn -gt 0 -and $ex -eq $rn)
        $acc = if ($rn -gt 0) { '{0}/{1} revs exact' -f $ex, $rn } else { 'waiting for Z' }
        Write-Host ('{0}  ABZ RPM = {1,9:F3} avg16  {2,9:F3} live  {3,9:F3} last rev   {4}' -f (Get-Date -Format 'HH:mm:ss'), $ra, $rv, $rl, $acc) -ForegroundColor $(if ($ok) { 'Green' } elseif ($rn -gt 0) { 'Yellow' } else { 'Gray' })
        $sa = (S32 (V $m 'dbg_spi_rpm_avg_x1000')) / 1000.0; $sr = (S32 (V $m 'dbg_spi_rpm_x1000')) / 1000.0
        $sn = (S32 (V $m 'dbg_spi_rpm_min_x1000')) / 1000.0; $sx = (S32 (V $m 'dbg_spi_rpm_max_x1000')) / 1000.0
        Write-Host ('          SPI RPM = {0,9:F3} avg1s  {1,9:F3} raw1ms   raw {2:F1}..{3:F1}   {4} samples/s  fault={5} outliers={6}' -f $sa, $sr, $sn, $sx, (V $m 'dbg_spi_rate_hz'), (V $m 'dbg_spi_rejected'), (V $m 'dbg_spi_outliers')) -ForegroundColor Cyan
        if ($ra -gt 0 -and $sa -gt 0) {
            Write-Host ('          ABZ live - SPI avg = {0:+0.000;-0.000} RPM ({1:+0.000;-0.000}%)   clock {2:F0} Hz' -f ($rv - $sa), (100.0 * ($rv - $sa) / $sa), (V $m 'dbg_clk_hz')) -ForegroundColor DarkGray
        }
    } elseif ($Rpm -and $sym.ContainsKey('dbg_rev_period_avg')) {
        $clk = V $m 'dbg_sysclk'; $pa = V $m 'dbg_rev_period_avg'; $pl = V $m 'dbg_rev_period'
        $rn  = V $m 'dbg_rev_n';  $ex = V $m 'dbg_rev_exact'
        $ra  = if ($pa -gt 0) { 60.0 * $clk / $pa } else { 0 }
        $rl  = if ($pl -gt 0) { 60.0 * $clk / $pl } else { 0 }
        $ok  = ($rn -gt 0 -and $ex -eq $rn)
        $acc = if ($rn -gt 0) { '{0}/{1} revs exactly 4096 counts' -f $ex, $rn } else { 'waiting for Z pulses' }
        Write-Host ('{0}   ABZ RPM = {1,8:F2} avg  {2,8:F2} last rev   {3}' -f (Get-Date -Format 'HH:mm:ss'), $ra, $rl, $acc) -ForegroundColor $(if ($ok) { 'Green' } elseif ($rn -gt 0) { 'Yellow' } else { 'Gray' })
        if ($sym.ContainsKey('dbg_spi_rpm_x100')) {
            $sr = (S32 (V $m 'dbg_spi_rpm_x100')) / 100.0
            $sn = (S32 (V $m 'dbg_spi_rpm_min_x100')) / 100.0; $sx = (S32 (V $m 'dbg_spi_rpm_max_x100')) / 100.0
            $sa = if ($sym.ContainsKey('dbg_spi_rpm_avg_x100')) { (S32 (V $m 'dbg_spi_rpm_avg_x100')) / 100.0 } else { 0 }
            Write-Host ('           SPI RPM = {0,8:F2} avg  {1,8:F2} raw        raw min {2:F2}  max {3:F2}   bad frames dropped={4}' -f $sa, $sr, $sn, $sx, (V $m 'dbg_spi_rejected')) -ForegroundColor Cyan
        }
    } else {
        $id   = V $m 'dbg_chip_id'
        $rev  = V $m 'dbg_chip_rev'
        $raw  = '{0:X8}{1:X8}' -f (V $m 'dbg_raw_id_hi'), (V $m 'dbg_raw_id_lo')
        $runs = V $m 'dbg_count'
        if ($id -eq 0x1D) {
            $txt = 'iC-TW39 ANSWERING'; $col = 'Green'
        } elseif ($raw -in 'FFFFFFFFFFFFFFFF','EFFFFFFFFFFFFFFF','0000000000000000') {
            $txt = 'no answer (line idle)'; $col = 'Yellow'
        } else {
            $txt = 'replied, but not an iC-TW39 ID'; $col = 'Yellow'
        }
        Write-Host ('{0}  CHIP_ID=0x{1:X4} (want 0x001D)  REV=0x{2:X4}  raw=0x{3}  [{4}]  checks={5}' -f (Get-Date -Format 'HH:mm:ss'), $id, $rev, $raw, $txt, $runs) -ForegroundColor $col
        if ($id -eq 0x1D) {
            # Position packet: [63:32] revolution count, [31:6] angle (26 bit), [5:0] status.
            # ASSUMPTION: the 26-bit angle field spans one full turn, 360 deg = 2^26.
            $posHi = [uint32](V $m 'dbg_raw_pos_hi'); $posLo = [uint32](V $m 'dbg_raw_pos_lo')
            $ang = [uint32]($posLo -shr 6)
            $deg = $ang / 67108864.0 * 360.0
            $rc  = [int32]($posHi -band 0xFFFFFF)   # 24-bit revolution counter, signed
            if ($rc -ge 0x800000) { $rc = $rc - 0x1000000 }
            if ($sym.ContainsKey('dbg_turns')) { $rc = S32 (V $m 'dbg_turns') }   # counted from the angle (chip's RC is unreliable)
            $st  = $posLo -band 0x3F
            $flags = @()
            if ($st -band 0x20) { $flags += 'FATAL-FAULT' }
            if ($st -band 0x10) { $flags += 'status-active' }
            if ($st -band 0x08) { $flags += 'new-pos-written' }
            if ($st -band 0x02) { $flags += 'biss-frame' }
            if ($st -band 0x01) { $flags += 'biss-rw' }
            if ($flags.Count -eq 0) { $flags = @('ok') }
            # 36-slot dial: the # moves around as you turn the magnet
            $slot = [int][math]::Floor($deg / 10.0) % 36
            $dial = (0..35 | ForEach-Object { if ($_ -eq $slot) { '#' } else { '.' } }) -join ''
            $col2 = if ($st -band 0x20) { 'Red' } else { 'Green' }
            Write-Host ('          ANGLE = {0,8:F3} deg   [{1}]   turns={2}   status=0x{3:X2} ({4})   samples={5}' -f $deg, $dial, $rc, $st, ($flags -join ', '), (V $m 'dbg_pos_count')) -ForegroundColor $col2
        }
        if ($hasAbz) {
        $abzCnt = S32 $m[[uint32]0x40000024]
        $abzDelta = if ($null -eq $prevCnt) { 0 } else { $abzCnt - $prevCnt }
        $prevCnt = $abzCnt
        $ia = $m[[uint32]0x48000010]; $ic = $m[[uint32]0x48000810]
        $lvA = $ia -band 1; $lvB = ($ia -shr 1) -band 1; $lvZ = ($ic -shr 3) -band 1
        $abzDir = if ($abzDelta -gt 0) { 'forward' } elseif ($abzDelta -lt 0) { 'reverse' } else { 'still' }
        $abzCol = if ($abzDelta -ne 0) { 'Cyan' } else { 'Gray' }
        Write-Host ('          ABZ   : count={0,10}  change={1,7} ({2})  A={3} B={4} Z={5}  Z pulses={6}' -f $abzCnt, $abzDelta, $abzDir, $lvA, $lvB, $lvZ, (V $m 'dbg_z_count')) -ForegroundColor $abzCol
        }
        if ($sym.ContainsKey('dbg_abz_count')) {
            $cnt3  = S32 (V $m 'dbg_abz_count')
            $angS  = S32 (V $m 'dbg_angle_signed')
            $angSd = $angS / 67108864.0 * 360.0
            Write-Host ('          ABZ   : count={0,9}  Z pulses={1}  count@Z={2}  double-steps={3}   (SPI angle moved {4:F1} deg net)' -f $cnt3, (V $m 'dbg_z_count'), (S32 (V $m 'dbg_count_at_z')), (V $m 'dbg_abz_err'), $angSd) -ForegroundColor Cyan
            if ($null -ne $prev3) {
                $dc = $cnt3 - $prev3[0]; $da = $angSd - $prev3[1]
                # Only meaningful at hand speed: SPI is sampled every 20 ms, so above ~2 rev/s it aliases.
                if ([math]::Abs($da) -gt 5 -and [math]::Abs($dc) -gt 5 -and [math]::Abs($dc) -lt 8192 * $Interval) {
                    $dirTxt = if (($dc -gt 0) -eq ($da -gt 0)) { 'SAME direction as SPI angle' } else { 'OPPOSITE direction to SPI angle (swap A/B)' }
                    Write-Host ('                  this second: ABZ {0:+#;-#;0} counts, SPI {1:+0.0;-0.0} deg  ->  {2:F2} counts/deg, {3}' -f $dc, $da, ([math]::Abs($dc / $da)), $dirTxt) -ForegroundColor Green
                }
            }
            $prev3 = @($cnt3, $angSd)
            if ($sym.ContainsKey('dbg_rev_n')) {
                $rn = V $m 'dbg_rev_n'; $clk = V $m 'dbg_sysclk'; $per = V $m 'dbg_rev_period'
                $rpmLast = if ($per -gt 0 -and $clk -gt 0) { 60.0 * $clk / $per } else { 0 }
                if ($rn -gt 0) {
                    $ex = V $m 'dbg_rev_exact'; $nr = V $m 'dbg_rev_near'
                    $pct = 100.0 * $ex / $rn
                    $rcol = if ($ex -eq $rn) { 'Green' } elseif ($nr -eq $rn) { 'Yellow' } else { 'Red' }
                    Write-Host ('          REV CHECK: {0} revs  last={1} counts (want 4096)  min={2} max={3}  exact={4} ({5:F1}%)  within+-4={6}   cpu={7} MHz' -f $rn, (S32 (V $m 'dbg_rev_last')), (S32 (V $m 'dbg_rev_min')), (S32 (V $m 'dbg_rev_max')), $ex, $pct, $nr, [int]($clk / 1e6)) -ForegroundColor $rcol
                    if ($sym.ContainsKey('dbg_rev_period_avg')) {
                        $pa = V $m 'dbg_rev_period_avg'; $pmin = V $m 'dbg_rev_period_min'; $pmax = V $m 'dbg_rev_period_max'
                        $rpmAvg = if ($pa -gt 0) { 60.0 * $clk / $pa } else { 0 }
                        $rpmHi  = if ($pmin -gt 0) { 60.0 * $clk / $pmin } else { 0 }
                        $rpmLo  = if ($pmax -gt 0) { 60.0 * $clk / $pmax } else { 0 }
                        if ($sym.ContainsKey('dbg_abz_rpm_avg_x1000')) {
                            $rpmAvg = (S32 (V $m 'dbg_abz_rpm_avg_x1000')) / 1000.0; $rpmLast = (S32 (V $m 'dbg_abz_rpm_rev_x1000')) / 1000.0
                            $ck = [double](V $m 'dbg_clk_hz')
                            $rpmHi = if ($pmin -gt 0) { 60.0 * $ck / $pmin } else { 0 }; $rpmLo = if ($pmax -gt 0) { 60.0 * $ck / $pmax } else { 0 }
                            Write-Host ('          SPI RPM  : avg(1 s)={0:F3}  raw(1 ms)={1:F3}  raw min={2:F3}  raw max={3:F3}  {4} samples/s  outliers={5}' -f ((S32 (V $m 'dbg_spi_rpm_avg_x1000')) / 1000.0), ((S32 (V $m 'dbg_spi_rpm_x1000')) / 1000.0), ((S32 (V $m 'dbg_spi_rpm_min_x1000')) / 1000.0), ((S32 (V $m 'dbg_spi_rpm_max_x1000')) / 1000.0), (V $m 'dbg_spi_rate_hz'), (V $m 'dbg_spi_outliers')) -ForegroundColor Cyan
                            Write-Host ('          ABZ RPM  : live(full turn)={0:F3}' -f ((S32 (V $m 'dbg_abz_rpm_live_x1000')) / 1000.0)) -ForegroundColor Green
                        } elseif ($sym.ContainsKey('dbg_spi_rpm_x100')) {
                            Write-Host ('          SPI RPM  : avg(16 samples)={3:F2}  raw={0:F2}  raw min={1:F2}  raw max={2:F2}' -f ((S32 (V $m 'dbg_spi_rpm_x100')) / 100.0), ((S32 (V $m 'dbg_spi_rpm_min_x100')) / 100.0), ((S32 (V $m 'dbg_spi_rpm_max_x100')) / 100.0), ((S32 (V $m 'dbg_spi_rpm_avg_x100')) / 100.0)) -ForegroundColor Cyan
                        }
                        Write-Host ('          RPM      : avg(16 revs)={0:F2}   last rev={1:F2}   range {2:F2} .. {3:F2}   Z ignored={4}  bad SPI frames dropped={5}' -f $rpmAvg, $rpmLast, $rpmLo, $rpmHi, (V $m 'dbg_z_rejected'), (V $m 'dbg_spi_rejected')) -ForegroundColor Green
                    }
                } else {
                    Write-Host ('          REV CHECK: waiting for 2 Z pulses   cpu={0} MHz' -f [int]($clk / 1e6)) -ForegroundColor Gray
                }
            }
        }
        if ($sym.ContainsKey('dbg_edge_pa0')) {
            $e0 = V $m 'dbg_edge_pa0'; $e1 = V $m 'dbg_edge_pa1'; $e3 = V $m 'dbg_edge_pc3'
            $travelDeg = (V $m 'dbg_travel') / 67108864.0 * 360.0
            Write-Host ('          EDGES : PA0={0}  PA1={1}  PC3={2}   |   magnet travel so far = {3:F1} deg' -f $e0, $e1, $e3, $travelDeg) -ForegroundColor Cyan
            if ($null -ne $prevE) {
                $dd = $travelDeg - $prevTravel
                Write-Host ('                  since last read: PA0 +{0}  PA1 +{1}  PC3 +{2}  over {3:F1} deg of movement' -f ($e0-$prevE[0]), ($e1-$prevE[1]), ($e3-$prevE[2]), $dd) -ForegroundColor Cyan
            }
            $prevE = @($e0, $e1, $e3); $prevTravel = $travelDeg
        }
    }
    if ($m.Count -gt 0 -and $sym.ContainsKey('dbg_can_tx')) {
        $psr = [uint32](V $m 'dbg_can_psr'); $tec = [uint32](V $m 'dbg_can_ecr') -band 0xFF
        $state = if ($psr -band 0x80) { 'BUS OFF (wiring / transceiver problem)' }
                 elseif (($psr -band 0x18) -eq 0) { 'NOT SENDING: CAN RX pin PB5 is stuck low - check transceiver power and CANH/CANL' }
                 elseif ($psr -band 0x20) { 'NO RECEIVER answering (no ACK) - check CANH/CANL, GND, bitrate' }
                 else { 'OK, frames are being acknowledged' }
        Write-Host ('          CAN2  : sent={0}  skipped={1}  tx errors={2}  [{3}]' -f (V $m 'dbg_can_tx'), (V $m 'dbg_can_drop'), $tec, $state) -ForegroundColor $(if (($psr -band 0xA0) -or (($psr -band 0x18) -eq 0)) { 'Yellow' } else { 'Green' })
    }
    $n++
    if ($Count -gt 0 -and $n -ge $Count) { break }
    Start-Sleep -Seconds $Interval
}
