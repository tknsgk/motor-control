# Build and run the host unit tests on Windows.
#
# Needs a native C++ compiler: MSYS2 UCRT64 g++ (C:\msys64\ucrt64\bin) is used
# if g++ is not on PATH. cmake/ninja fall back to the STM32CubeIDE copies.
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)

if (-not (Get-Command g++ -ErrorAction SilentlyContinue)) {
    if (Test-Path 'C:\msys64\ucrt64\bin\g++.exe') { $env:Path = "C:\msys64\ucrt64\bin;$env:Path" }
    else { throw 'g++ not found: install MSYS2 (pacman -S mingw-w64-ucrt-x86_64-gcc) or add a compiler to PATH' }
}
foreach ($exe in 'cmake.exe', 'ninja.exe') {
    if (-not (Get-Command $exe -ErrorAction SilentlyContinue)) {
        $f = Get-ChildItem 'C:\ST' -Recurse -Filter $exe -ErrorAction SilentlyContinue | Select-Object -First 1
        if (-not $f) { throw "$exe not found" }
        $env:Path = "$($f.DirectoryName);$env:Path"
    }
}

$build = Join-Path $root 'build\tests'
$ErrorActionPreference = 'Continue'
cmake -S $root -B $build -G Ninja -DCMAKE_CXX_COMPILER=g++ -DCMAKE_C_COMPILER=gcc
if ($LASTEXITCODE -ne 0) { throw 'configure failed' }
cmake --build $build
if ($LASTEXITCODE -ne 0) { throw 'build failed' }
ctest --test-dir $build --output-on-failure
if ($LASTEXITCODE -ne 0) { throw 'tests failed' }
