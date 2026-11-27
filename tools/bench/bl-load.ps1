# SPDX-License-Identifier: BSD-3-Clause
#
# bl-load.ps1 -Image <x.image.bin> -BoardId N -Crc N [-Port COMx | -Wait S] [-DryRun]
#
# Loads a raw image through a PX4-style serial bootloader: sync, identify,
# erase the application area, program, compare the CRC the bootloader
# computes, start. Written from the protocol's behaviour only. The
# bootloader itself is never written: it programs from the start of its
# application area and has no address in the protocol. With -Wait it
# takes the first serial port that appears within S seconds (the
# bootloader's, after a reboot); -DryRun stops after the identification.
param([string]$Port, [Parameter(Mandatory)][string]$Image, [Parameter(Mandatory)][uint32]$BoardId,
    [Parameter(Mandatory)][uint32]$Crc, [int]$Wait = 0, [switch]$DryRun)
$ErrorActionPreference = 'Stop'
$img = [System.IO.File]::ReadAllBytes($Image)
if ($img.Length % 4 -ne 0) { throw "image length not a multiple of 4" }

# Protocol bytes.
$INSYNC = 0x12; $OK = 0x10; $EOC = 0x20
$GET_SYNC = 0x21; $GET_DEVICE = 0x22; $CHIP_ERASE = 0x23; $PROG_MULTI = 0x27
$GET_CRC = 0x29; $BOOT = 0x30
$PROG_MAX = 252

function Open-Port($n) {
    $q = New-Object System.IO.Ports.SerialPort $n, 115200
    $q.ReadTimeout = 500; $q.WriteTimeout = 2000; $q.DtrEnable = $true
    $q.Open(); return $q
}
$p = $null
if ($Wait -gt 0) {
    $before = [System.IO.Ports.SerialPort]::GetPortNames()
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    while ($sw.Elapsed.TotalSeconds -lt $Wait -and -not $p) {
        foreach ($n in ([System.IO.Ports.SerialPort]::GetPortNames() | Where-Object { $before -notcontains $_ })) {
            try { $p = Open-Port $n; $Port = $n; break } catch { }
        }
        Start-Sleep -Milliseconds 50
    }
    if (-not $p) { throw "no new port within $Wait s" }
} else {
    if (-not $Port) { throw "give -Port or -Wait" }
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    while (-not $p -and $sw.Elapsed.TotalSeconds -lt 40) {
        try { $p = Open-Port $Port } catch { $p = $null; Start-Sleep -Milliseconds 100 }
    }
    if (-not $p) { throw "could not open $Port" }
}
function Read-Bytes($n, $ms = 1500) {
    $b = New-Object byte[] $n; $k = 0
    $t = [System.Diagnostics.Stopwatch]::StartNew()
    while ($k -lt $n -and $t.ElapsedMilliseconds -lt $ms) { try { $k += $p.Read($b, $k, $n - $k) } catch [System.TimeoutException] { } }
    if ($k -lt $n) { throw "short read $k of $n" }
    return , $b
}
function Wait-Sync($ms = 1500) {
    $s = Read-Bytes 2 $ms
    if ($s[0] -ne $INSYNC -or $s[1] -ne $OK) { throw ("bootloader said {0:x2} {1:x2}" -f $s[0], $s[1]) }
}
try {
    $synced = $false
    for ($i = 0; $i -lt 20 -and -not $synced; $i++) {
        $p.DiscardInBuffer(); $p.Write([byte[]]($GET_SYNC, $EOC), 0, 2)
        try { Wait-Sync 300; $synced = $true } catch { }
    }
    if (-not $synced) { throw "no sync on $Port" }
    # Device info 1..4: bootloader revision, board id, board revision, application flash bytes.
    $info = @{}
    foreach ($k in 1..4) {
        $p.Write([byte[]]($GET_DEVICE, $k, $EOC), 0, 3)
        $d = Read-Bytes 4; Wait-Sync
        $info[$k] = [BitConverter]::ToUInt32($d, 0)
    }
    Write-Output ("{0}: revision {1}, board id {2}, application flash {3} B; image {4} B" -f $Port, $info[1], $info[2], $info[4], $img.Length)
    if ($info[2] -ne $BoardId) { throw "board id $($info[2]) is not $BoardId" }
    if ($img.Length -gt $info[4]) { throw "image larger than the application flash" }
    if ($info[1] -lt 3) { throw "bootloader too old for the CRC check" }
    if ($DryRun) { Write-Output "dry run: nothing erased or written"; return }
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $p.Write([byte[]]($CHIP_ERASE, $EOC), 0, 2)
    Wait-Sync 40000
    Write-Output ("erased in {0:N1} s" -f $sw.Elapsed.TotalSeconds)
    $sw.Restart()
    $buf = New-Object byte[] ($PROG_MAX + 3)
    for ($at = 0; $at -lt $img.Length; $at += $PROG_MAX) {
        $n = [Math]::Min($PROG_MAX, $img.Length - $at)
        $buf[0] = $PROG_MULTI; $buf[1] = [byte]$n
        [Array]::Copy($img, $at, $buf, 2, $n)
        $buf[2 + $n] = $EOC
        $p.Write($buf, 0, $n + 3)
        Wait-Sync 3000
    }
    Write-Output ("programmed in {0:N1} s" -f $sw.Elapsed.TotalSeconds)
    $p.Write([byte[]]($GET_CRC, $EOC), 0, 2)
    $d = Read-Bytes 4 10000; Wait-Sync
    $got = [BitConverter]::ToUInt32($d, 0)
    Write-Output ("crc: bootloader 0x{0:x8}, expected 0x{1:x8}" -f $got, $Crc)
    if ($got -ne $Crc) { throw "CRC mismatch: the board stays in its bootloader, nothing is started" }
    $p.Write([byte[]]($BOOT, $EOC), 0, 2)
    try { Wait-Sync 1000 } catch { }
    Write-Output "started"
} finally { try { $p.Close() } catch { } }
