# run_cmake_clang.ps1 — Clang 交叉编译脚本 (aarch64-linux-gnu)
# 不依赖 Docker/WSL，直接在 Windows 上用 MSYS2 + Clang 交叉编译
#
# 用法:
#   powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1
#   powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1 -Clean  # 清除重建

param([switch]$Clean)

$ws = $PSScriptRoot
$env:PATH = "C:\msys64\mingw64\bin;C:\msys64\usr\bin;" + $env:PATH
$sysroot = "$ws\build\sysroot"
$bd = "$ws\build-clang"

# 清除重建
if($Clean -and (Test-Path $bd)){
    Write-Host "Cleaning build directory..." -ForegroundColor Yellow
    Remove-Item $bd -Recurse -Force
}

if(-not (Test-Path $bd)){ New-Item -ItemType Directory -Path $bd -Force | Out-Null }
Set-Location $bd

# Step 1: CMake Configure
Write-Host "=== CMake Configure ===" -ForegroundColor Cyan
& "C:\msys64\mingw64\bin\cmake.exe" -G "Ninja" `
    -DCMAKE_TOOLCHAIN_FILE="$ws\toolchain-clang.cmake" `
    -DCMAKE_BUILD_TYPE=Release `
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON `
    "-DCMAKE_POLICY_VERSION_MINIMUM=3.5" `
    -DBOOST_INCLUDEDIR="$sysroot\usr\include" `
    -DBOOST_LIBRARYDIR="$sysroot\usr\lib\aarch64-linux-gnu" `
    "$ws"

if($LASTEXITCODE -ne 0){
    Write-Host "CMake configure failed!" -ForegroundColor Red
    exit 1
}

# Step 2: Ninja Build
Write-Host ""
Write-Host "=== Ninja Build ===" -ForegroundColor Cyan
& "C:\msys64\mingw64\bin\ninja.exe" -j4

if($LASTEXITCODE -eq 0){
    Write-Host ""
    Write-Host "Build succeeded!" -ForegroundColor Green
    # 列出产物
    Write-Host "Output files:" -ForegroundColor Yellow
    Get-ChildItem $bd -Filter "*.so" -Recurse | ForEach-Object { "  $($_.FullName.Replace($bd, '.'))" }
    Get-ChildItem $bd -Filter "*.a" -Recurse | ForEach-Object { "  $($_.FullName.Replace($bd, '.'))" }
    Get-ChildItem $bd -Filter "control_task*" -File -Recurse | ForEach-Object { "  $($_.FullName.Replace($bd, '.'))" }
} else {
    Write-Host "Build completed with errors." -ForegroundColor Yellow
}
