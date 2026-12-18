# Flash a firmware image to the B-G431B-ESC1 on Windows.
#
#   powershell -ExecutionPolicy Bypass -File tools\flash.ps1                       # build\release\bringup_current_sense.elf
#   powershell -ExecutionPolicy Bypass -File tools\flash.ps1 -Image path\to\fw.elf
#   powershell -ExecutionPolicy Bypass -File tools\flash.ps1 -Method drive -Image path\to\fw.bin
#
# Methods:
#   openocd (default for .elf): program + verify + reset through OpenOCD.
#   drive   (default for .bin): copy the .bin onto the ST-LINK USB drive.
param(
    [string]$Image = '',
    [ValidateSet('auto','openocd','drive')] [string]$Method = 'auto',
    [string]$OpenOcd = ''
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
if (-not $Image) { $Image = Join-Path $root 'build\release\bringup_current_sense.elf' }
$Image = (Resolve-Path $Image).Path
if ($Method -eq 'auto') { $Method = if ($Image -like '*.bin') { 'drive' } else { 'openocd' } }

function Find-StlinkDrive {
    Get-CimInstance Win32_LogicalDisk -Filter 'DriveType=2' |
        Where-Object { $_.VolumeName -like 'DIS_*' -or $_.VolumeName -like 'NODE_*' -or
                       (Test-Path (Join-Path ($_.DeviceID + '\') 'DETAILS.TXT')) } |
        Select-Object -First 1
}

if ($Method -eq 'drive') {
    if ($Image -notlike '*.bin') { throw 'drive method needs a .bin image' }
    $d = Find-StlinkDrive
    if (-not $d) { throw 'ST-LINK USB drive not found. Is the board connected?' }
    $dst = $d.DeviceID + '\'
    Write-Host "copying $Image -> $dst ($($d.VolumeName))"
    Copy-Item $Image $dst -Force
    Start-Sleep -Seconds 3
    $fail = Join-Path $dst 'FAIL.TXT'
    if (Test-Path $fail) { Get-Content $fail; throw 'programming failed (FAIL.TXT)' }
    Write-Host 'done'
    return
}

# OpenOCD
if (-not $OpenOcd) {
    $g = Get-Command openocd -ErrorAction SilentlyContinue
    if ($g) { $OpenOcd = $g.Source }
    else {
        $p = Get-ChildItem 'C:\ST' -Recurse -Filter openocd.exe -ErrorAction SilentlyContinue | Select-Object -First 1
        if (-not $p) { throw 'openocd not found: install xPack OpenOCD or pass -OpenOcd <path>' }
        $OpenOcd = $p.FullName
    }
}
$ocdArgs = @()
if ($OpenOcd -like 'C:\ST\*') {
    # ST's OpenOCD fork: scripts live in another plugin, and interface/stlink.cfg
    # recurses with ST's target scripts, so use the DAP interface directly.
    $s = Get-ChildItem 'C:\ST' -Recurse -Directory -Filter st_scripts -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($s) { $ocdArgs += @('-s', $s.FullName) }
    $ocdArgs += @('-f', 'interface/stlink-dap.cfg', '-c', 'transport select dapdirect_swd')
} else {
    $ocdArgs += @('-f', 'interface/stlink.cfg')
}
$img = $Image -replace '\\', '/'
$ocdArgs += @('-f', 'target/stm32g4x.cfg', '-c', "program `"$img`" verify reset exit")
Write-Host "$OpenOcd $($ocdArgs -join ' ')"
# OpenOCD logs to stderr; don't let PowerShell 5.1 turn that into a terminating error.
$ErrorActionPreference = 'Continue'
& $OpenOcd @ocdArgs 2>&1 | ForEach-Object { "$_" } | Where-Object { $_ -notmatch 'DEPRECATED' }
if ($LASTEXITCODE -ne 0) { throw "OpenOCD failed (exit $LASTEXITCODE)" }
