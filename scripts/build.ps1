# Configure + build Release into build/. Idempotent; works from any cwd.
$ErrorActionPreference = 'Stop'
$Root = Split-Path -Parent $PSScriptRoot
$Clion = 'C:/Program Files/JetBrains/CLion 2026.2.4.1/bin'
$env:PATH = "$Clion/mingw/bin;$Clion/cmake/win/x64/bin;$Clion/ninja/win/x64;$env:PATH"
$Cmake = "$Clion/cmake/win/x64/bin/cmake.exe"
$Obj = Join-Path $Root 'build/cmake'
& $Cmake -S $Root -B $Obj -G Ninja -DCMAKE_BUILD_TYPE=Release `
    -DCMAKE_CXX_COMPILER="$Clion/mingw/bin/g++.exe" -DCMAKE_MAKE_PROGRAM="$Clion/ninja/win/x64/ninja.exe"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $Cmake --build $Obj --config Release
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Write-Host "Built: $Root/build/nest.exe, $Root/build/nest_tests.exe"
