# Configure and build the firmware on Windows.
#
# Uses cmake, ninja and arm-none-eabi-gcc from PATH. If any is missing, falls
# back to the copies bundled with STM32CubeIDE (C:\ST\STM32CubeIDE_*).
#
#   powershell -ExecutionPolicy Bypass -File tools\build.ps1            # Release
#   powershell -ExecutionPolicy Bypass -File tools\build.ps1 -Debug
param([switch]$Debug, [switch]$Clean)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)

function Add-ToolDir([string]$exe) {
    if (Get-Command $exe -ErrorAction SilentlyContinue) { return }
    $found = Get-ChildItem 'C:\ST' -Recurse -Filter $exe -ErrorAction SilentlyContinue | Select-Object -First 1
    if (-not $found) { throw "$exe not found. Install it or add it to PATH (see README)." }
    $env:Path = "$($found.DirectoryName);$env:Path"
    Write-Host "using $($found.FullName)"
}
Add-ToolDir 'cmake.exe'
Add-ToolDir 'ninja.exe'
Add-ToolDir 'arm-none-eabi-g++.exe'

$type = if ($Debug) { 'Debug' } else { 'Release' }
$build = Join-Path $root "build\$($type.ToLower())"
if ($Clean -and (Test-Path $build)) { Remove-Item $build -Recurse -Force }

cmake -S $root -B $build -G Ninja "-DCMAKE_BUILD_TYPE=$type" "-DCMAKE_TOOLCHAIN_FILE=$root\cmake\arm-none-eabi.cmake"
if ($LASTEXITCODE -ne 0) { throw 'cmake configure failed' }
cmake --build $build
if ($LASTEXITCODE -ne 0) { throw 'build failed' }
Write-Host "output: $build"
