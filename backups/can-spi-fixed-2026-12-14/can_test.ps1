# CAN self-test of the STM32 board. No Teensy or other CAN node is needed.
#
# Usage:
#   powershell -NoProfile -ExecutionPolicy Bypass -File "<project>\tools\can_test.ps1"
#
# Test 1 (internal loopback): the CAN block sends to itself inside the chip.
# Test 2 (external loopback): the chip also drives its TX pin PB6, and needs no ACK.
#        Meanwhile PB6 (TX) and PB5 (RX) are watched for activity. A powered, working
#        transceiver copies TX back to RX, so PB5 must toggle too.
# Edges are caught with the EXTI "pending" flags. The board is reset at the end.

$ide  = 'C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins'
$prog = (Get-ChildItem "$ide\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer*\tools\bin\STM32_Programmer_CLI.exe" | Select-Object -First 1).FullName
$nm   = (Get-ChildItem "$ide\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32*\tools\bin\arm-none-eabi-nm.exe" | Select-Object -First 1).FullName
$elf  = "$PSScriptRoot\MagneticEncoder.elf"

$txCount = $null
& $nm $elf | ForEach-Object { if ($_ -match '^([0-9a-f]{8}) [BbDd] dbg_can_tx$') { $txCount = '0x' + $Matches[1] } }
if (-not $txCount) { Write-Error 'This firmware has no CAN code (dbg_can_tx not found)'; exit 1 }

function Invoke-Prog {
    for ($try = 1; $try -le 5; $try++) {
        $out = & $prog -c port=SWD mode=HOTPLUG @args 2>&1
        if (-not ($out | Select-String 'DEV_USB_COMM_ERR')) { break }   # USB hiccup: try again
        Start-Sleep -Seconds 2
    }
    $out
}
function Read-Reg($addr) {
    $line = Invoke-Prog -r32 $addr 4 | Select-String '^0x[0-9A-F]{8} :' | Select-Object -First 1
    if (-not $line) { Write-Host 'Cannot read the chip (ST-Link connected? board powered?)' -ForegroundColor Red; exit 1 }
    [Convert]::ToUInt32(($line.Line -split ':')[1].Trim(), 16)
}
function Write-Reg($addr, [uint32]$value) { Invoke-Prog -w32 $addr ('0x{0:X8}' -f $value) | Out-Null }

$CCCR = '0x40006818'; $TEST = '0x40006810'
$EXTICR2 = '0x4001000C'; $IMR = '0x40010400'; $RTSR = '0x40010408'; $FTSR = '0x4001040C'; $PR = '0x40010414'

function Test-Loopback([bool]$external) {
    Invoke-Prog -rst | Out-Null
    Start-Sleep -Milliseconds 500
    # Watch PB5 and PB6 for rising and falling edges (lines 5 and 6, no interrupt enabled in the NVIC).
    Write-Reg $EXTICR2 (((Read-Reg $EXTICR2) -band 0xFFFFF00F) -bor 0x110)
    Write-Reg $RTSR ((Read-Reg $RTSR) -bor 0x60)
    Write-Reg $FTSR ((Read-Reg $FTSR) -bor 0x60)
    Write-Reg $IMR  ((Read-Reg $IMR)  -bor 0x60)
    # Stop CAN, switch on loopback test mode (MON = 1 keeps the TX pin quiet = internal), start.
    $mode = if ($external) { 0x1080 } else { 0x10A0 }
    Write-Reg $CCCR 0x1001
    Write-Reg $CCCR 0x1003
    Write-Reg $CCCR ($mode -bor 3)
    Write-Reg $TEST 0x10
    Write-Reg $CCCR $mode
    Start-Sleep -Milliseconds 300
    Write-Reg $PR 0x60                      # clear the edge flags (reads back 0, the tool may call that an error)
    $a = Read-Reg $txCount
    Start-Sleep -Seconds 1
    $b = Read-Reg $txCount
    $edges = Read-Reg $PR
    [pscustomobject]@{
        Sent    = $b - $a
        TxError = (Read-Reg '0x40006840') -band 0xFF
        TxMoves = [bool]($edges -band 0x40)
        RxMoves = [bool]($edges -band 0x20)
    }
}

Write-Host 'Test 1: internal loopback (inside the chip only)...'
$t1 = Test-Loopback $false
Write-Host 'Test 2: external loopback (drives the TX pin)...'
$t2 = Test-Loopback $true
Invoke-Prog -rst | Out-Null                  # back to normal operation

Write-Host ''
Write-Host ('Test 1: frames sent={0}  errors={1}  PB6 toggles={2}' -f $t1.Sent, $t1.TxError, $t1.TxMoves)
Write-Host ('Test 2: frames sent={0}  errors={1}  PB6 toggles={2}  PB5 toggles={3}' -f $t2.Sent, $t2.TxError, $t2.TxMoves, $t2.RxMoves)
Write-Host ''
if ($t1.Sent -gt 0) { Write-Host 'PASS  STM32 CAN block and bit timing work' -ForegroundColor Green }
else { Write-Host 'FAIL  STM32 CAN block does not send even to itself (firmware problem)' -ForegroundColor Red }
if ($t2.TxMoves) { Write-Host 'PASS  CAN signal is coming out of the TX pin PB6' -ForegroundColor Green }
else { Write-Host 'FAIL  nothing on the TX pin PB6' -ForegroundColor Red }
if ($t2.RxMoves) { Write-Host 'PASS  transceiver copies it back to the RX pin PB5' -ForegroundColor Green }
else { Write-Host 'FAIL  RX pin PB5 never moves: transceiver is not responding (power / wiring / enable)' -ForegroundColor Red }
