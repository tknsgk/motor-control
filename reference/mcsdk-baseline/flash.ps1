# Flash sunnysky_test firmware to B-G431B-ESC1 without STM32CubeIDE / CubeProgrammer.
#   Usage:  powershell -ExecutionPolicy Bypass -File .\flash.ps1            (auto: drag&drop, else OpenOCD)
#           powershell -ExecutionPolicy Bypass -File .\flash.ps1 -Method openocd
param(
    [ValidateSet('auto','drive','openocd')] [string]$Method = 'auto',
    [string]$OpenOcd = ''
)
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$bin  = Join-Path $here 'sunnysky_test.bin'
$elf  = Join-Path $here 'sunnysky_test.elf'

function Find-StlinkDrive {
    # ST-LINK/V2-1 shows up as a USB drive (label like NODE_G431CB) containing DETAILS.TXT
    Get-CimInstance Win32_LogicalDisk -Filter 'DriveType=2' |
        Where-Object { $_.VolumeName -like 'NODE_*' -or (Test-Path (Join-Path ($_.DeviceID + '\') 'DETAILS.TXT')) } |
        Select-Object -First 1
}

function Invoke-DriveFlash {
    $d = Find-StlinkDrive
    if (-not $d) { return $false }
    $root = $d.DeviceID + '\'
    Write-Host "ST-LINK drive found: $root ($($d.VolumeName)). Copying $bin ..."
    Copy-Item $bin $root -Force
    Start-Sleep -Seconds 3
    $fail = Join-Path $root 'FAIL.TXT'
    if (Test-Path $fail) { Write-Host (Get-Content $fail -Raw); throw 'Drag&drop programming FAILED (see FAIL.TXT).' }
    Write-Host 'Done. The ST-LINK programs the MCU and resets it (drive re-mounts).'
    return $true
}

function Find-OpenOcd {
    if ($OpenOcd) { return $OpenOcd }
    $g = Get-Command openocd -ErrorAction SilentlyContinue
    if ($g) { return $g.Source }
    $p = Get-ChildItem 'C:\ST' -Recurse -Filter openocd.exe -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($p) { return $p.FullName }
    throw 'openocd.exe not found. Install xPack OpenOCD or pass -OpenOcd <path>.'
}

function Invoke-OpenOcdFlash {
    $exe = Find-OpenOcd
    $args = @()
    if ($exe -like 'C:\ST\*') {
        # CubeIDE-bundled (ST fork) OpenOCD: scripts live in a separate plugin, and its
        # interface/stlink.cfg recurses with ST's target scripts -> use stlink-dap instead.
        $s = Get-ChildItem 'C:\ST' -Recurse -Directory -Filter st_scripts -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($s) { $args += @('-s', $s.FullName) }
        $args += @('-f','interface/stlink-dap.cfg','-c','transport select dapdirect_swd')
    } else {
        $args += @('-f','interface/stlink.cfg')
    }
    $elfFwd = $elf -replace '\\','/'
    $args += @('-f','target/stm32g4x.cfg',
               '-c', "program `"$elfFwd`" verify reset exit")
    Write-Host "Running: $exe $($args -join ' ')"
    & $exe @args
    if ($LASTEXITCODE -ne 0) { throw "OpenOCD failed (exit $LASTEXITCODE)." }
    Write-Host 'Done.'
}

switch ($Method) {
    'drive'   { if (-not (Invoke-DriveFlash)) { throw 'ST-LINK drive not found. Is the board connected by USB?' } }
    'openocd' { Invoke-OpenOcdFlash }
    'auto'    { if (-not (Invoke-DriveFlash)) { Write-Host 'No ST-LINK drive; trying OpenOCD...'; Invoke-OpenOcdFlash } }
}
