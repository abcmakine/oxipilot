# SPDX-License-Identifier: BSD-3-Clause
#
# cube-load.ps1 -Port COM7 -Image <x.image.bin> -BoardId N -Crc N [-OxiDeck <oxideck.exe>] [-DryRun]
#
# The load step of tools/bench/cube-flash.sh (the coordinator's alone: it
# opens serial ports). Closes a running OxiDeck (it holds -Port), starts
# bl-load.ps1 waiting for a new port, sends the running firmware the
# MAVLink reboot-to-bootloader command on -Port, waits for the load, and
# reopens OxiDeck on -Port with MCP commands when -OxiDeck is given.
param([string]$Port = 'COM7', [Parameter(Mandatory)][string]$Image, [Parameter(Mandatory)][uint32]$BoardId,
    [Parameter(Mandatory)][uint32]$Crc, [string]$OxiDeck = '', [switch]$DryRun)
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path

# MAVLink 2 COMMAND_LONG (id 76) from the ground station (system 255,
# component 190) to system 1, component 1: MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
# (246) with param1 = 3 (reboot and stay in the bootloader). The 45 bytes:
#   fd 21 00 00 00 ff be 4c 00 00 | 00 00 40 40, 24 x 00, f6 00 01 01 00 | 35 d2
function New-RebootToBootloaderFrame {
    $payload = New-Object byte[] 33
    [Array]::Copy([BitConverter]::GetBytes([single]3.0), 0, $payload, 0, 4) # param1
    [Array]::Copy([BitConverter]::GetBytes([uint16]246), 0, $payload, 28, 2) # command
    $payload[30] = 1; $payload[31] = 1; $payload[32] = 0 # target system, component, confirmation
    $head = [byte[]](0xFD, $payload.Length, 0, 0, 0, 255, 190, 76, 0, 0)
    $crc = 0xFFFF
    # X.25 CRC over everything after the start byte, then CRC_EXTRA (152).
    foreach ($b in ($head[1..9] + $payload + [byte[]](152))) {
        $t = ($b -bxor ($crc -band 0xFF)) -band 0xFF
        $t = ($t -bxor ($t -shl 4)) -band 0xFF
        $crc = (($crc -shr 8) -bxor ($t -shl 8) -bxor ($t -shl 3) -bxor ($t -shr 4)) -band 0xFFFF
    }
    return , [byte[]]($head + $payload + [byte[]](($crc -band 0xFF), ($crc -shr 8)))
}

Get-Process | Where-Object { $_.Name -like 'oxideck*' } | Stop-Process -Force
Start-Sleep 3

$job = Start-Job {
    param($script, $img, $id, $crc, $dry)
    if ($dry) { & $script -Image $img -BoardId $id -Crc $crc -Wait 20 -DryRun 2>&1 }
    else { & $script -Image $img -BoardId $id -Crc $crc -Wait 20 2>&1 }
} -ArgumentList (Join-Path $here 'bl-load.ps1'), $Image, $BoardId, $Crc, $DryRun.IsPresent
Start-Sleep -Milliseconds 500

$frame = New-RebootToBootloaderFrame
$p = New-Object System.IO.Ports.SerialPort $Port, 115200
$p.DtrEnable = $true
$p.Open()
try {
    Start-Sleep 1
    $p.Write($frame, 0, $frame.Length)
    Start-Sleep 1
} finally { $p.Close() }
Write-Output "reboot to bootloader sent on $Port"

Wait-Job $job -Timeout 150 | Out-Null
Receive-Job $job
$failed = $job.State -ne 'Completed'
Remove-Job $job -Force

if ($OxiDeck) {
    Start-Sleep 5
    $env:OXIDECK_SOURCE = "serial:$Port"
    $env:OXIDECK_MCP_COMMANDS = '1'
    Start-Process $OxiDeck -WorkingDirectory (Split-Path -Parent $OxiDeck)
    Write-Output "OxiDeck reopened on $Port"
}
if ($failed) { exit 1 }
