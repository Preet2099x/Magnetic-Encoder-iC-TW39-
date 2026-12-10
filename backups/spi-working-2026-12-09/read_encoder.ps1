# Live view of what the STM32 reads from the iC-TW39 over SPI3, via the ST-Link.
# No serial cable needed: it reads the firmware's dbg_* variables from RAM.
#
# Usage:
#   powershell -NoProfile -ExecutionPolicy Bypass -File "<project>\tools\read_encoder.ps1"
#   ... -Count 3        read 3 times then stop (default: run until Ctrl+C)
#   ... -Interval 0.5   seconds between reads
param(
    [int]$Count = 0,
    [double]$Interval = 1.0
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
$lo  = [uint32]($sym.Values | Measure-Object -Minimum).Minimum
$hi  = [uint32](($sym.Values | Measure-Object -Maximum).Maximum + 4)
$len = [int]($hi - $lo)

function Get-Words {
    $cli = @('-c','port=SWD','mode=HOTPLUG','-r32',('0x{0:X8}' -f $lo),$len)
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

$hasAbz = $sym.ContainsKey('dbg_z_count')   # ABZ readout only if the firmware has ABZ
$n = 0
$prevCnt = $null
while ($true) {
    $m = Get-Words
    if ($m.Count -eq 0) {
        Write-Host 'Could not read the chip (is the ST-Link connected / board powered / CubeIDE closed?)' -ForegroundColor Red
        $script:lastOut | Select-Object -Last 6 | ForEach-Object { Write-Host "    $_" -ForegroundColor DarkGray }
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
            Write-Host ('          ANGLE = {0,8:F3} deg   [{1}]   turns(RC)={2}   status=0x{3:X2} ({4})   samples={5}' -f $deg, $dial, $rc, $st, ($flags -join ', '), (V $m 'dbg_pos_count')) -ForegroundColor $col2
        }
        if ($hasAbz) {
        $abzCnt = [int32]$m[[uint32]0x40000024]
        $abzDelta = if ($null -eq $prevCnt) { 0 } else { $abzCnt - $prevCnt }
        $prevCnt = $abzCnt
        $ia = $m[[uint32]0x48000010]; $ic = $m[[uint32]0x48000810]
        $lvA = $ia -band 1; $lvB = ($ia -shr 1) -band 1; $lvZ = ($ic -shr 3) -band 1
        $abzDir = if ($abzDelta -gt 0) { 'forward' } elseif ($abzDelta -lt 0) { 'reverse' } else { 'still' }
        $abzCol = if ($abzDelta -ne 0) { 'Cyan' } else { 'Gray' }
        Write-Host ('          ABZ   : count={0,10}  change={1,7} ({2})  A={3} B={4} Z={5}  Z pulses={6}' -f $abzCnt, $abzDelta, $abzDir, $lvA, $lvB, $lvZ, (V $m 'dbg_z_count')) -ForegroundColor $abzCol
        }
    }
    $n++
    if ($Count -gt 0 -and $n -ge $Count) { break }
    Start-Sleep -Seconds $Interval
}
