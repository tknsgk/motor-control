# Print the board's UART output (ST-LINK virtual COM port) on Windows.
#
#   powershell -ExecutionPolicy Bypass -File tools\monitor.ps1              # auto-detect port, run until Ctrl+C
#   powershell -ExecutionPolicy Bypass -File tools\monitor.ps1 -Port COM5 -Seconds 10
param([string]$Port = '', [int]$Baud = 115200, [int]$Seconds = 0)
$ErrorActionPreference = 'Stop'

if (-not $Port) {
    $dev = Get-CimInstance Win32_PnPEntity |
        Where-Object { $_.Name -match 'STLink Virtual COM Port|STMicroelectronics.*\(COM\d+\)' } |
        Select-Object -First 1
    if (-not $dev -or $dev.Name -notmatch '\((COM\d+)\)') { throw 'ST-LINK virtual COM port not found; pass -Port COMx' }
    $Port = $Matches[1]
}

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, 'None', 8, 'One'
$sp.ReadTimeout = 200
$sp.Open()
Write-Host "--- $Port @ $Baud (Ctrl+C to stop) ---"
$deadline = if ($Seconds -gt 0) { (Get-Date).AddSeconds($Seconds) } else { [datetime]::MaxValue }
try {
    while ((Get-Date) -lt $deadline) {
        $text = $sp.ReadExisting()
        if ($text) { [Console]::Write($text) } else { Start-Sleep -Milliseconds 20 }
    }
} finally {
    $sp.Close()
}
