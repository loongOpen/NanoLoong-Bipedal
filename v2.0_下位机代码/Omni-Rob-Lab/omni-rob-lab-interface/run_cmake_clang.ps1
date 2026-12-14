# run_cmake_clang.ps1 — Clang 交叉编译脚本 (aarch64-linux-gnu)
# 不依赖 Docker/WSL, 直接在 Windows 上用 MSYS2 + Clang 交叉编译 ARM64 Linux 程序
# (参考 hardware_task_usbcan_o 项目已验证的方案)
#
# 依赖 (MSYS2 mingw64):
#   C:\msys64\mingw64\bin\{clang,clang++,cmake,ninja,ld.lld}.exe
#
# 产物: build-clang\navigation_task_tinker_usbcan
# sysroot: build-clang\sysroot (由 setup_sysroot.ps1 安装)
#
# 用法:
#   powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1
#   powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1 -Clean  # 清除重建

param([switch]$Clean)

$ws = $PSScriptRoot
$env:PATH = "C:\msys64\mingw64\bin;C:\msys64\usr\bin;" + $env:PATH
$sysroot = "$ws\build-clang\sysroot"
$bd = "$ws\build-clang"

# ── 前置检查 ──────────────────────────────────────────────
if(-not (Test-Path "C:\msys64\mingw64\bin\clang++.exe")){
    Write-Host "错误: 未找到 C:\msys64\mingw64\bin\clang++.exe" -ForegroundColor Red
    Write-Host "  请安装 MSYS2 及 mingw-w64-x86_64-clang 工具链"
    exit 1
}

if(-not (Test-Path "$sysroot\usr\lib\aarch64-linux-gnu\libc.so.6")){
    Write-Host "错误: 未找到 ARM64 sysroot ($sysroot)" -ForegroundColor Red
    Write-Host "  请先运行: powershell -ExecutionPolicy Bypass -File setup_sysroot.ps1"
    exit 1
}

# ── 清除重建 ──────────────────────────────────────────────
# 注意: 只清理构建文件, 保留 build-clang\sysroot (避免重复复制 424MB)
if($Clean -and (Test-Path $bd)){
    Write-Host "Cleaning build files (保留 sysroot)..." -ForegroundColor Yellow
    Get-ChildItem $bd | Where-Object { $_.Name -ne "sysroot" } | Remove-Item -Recurse -Force
}

if(-not (Test-Path $bd)){ New-Item -ItemType Directory -Path $bd -Force | Out-Null }
Set-Location $bd

# ── Step 1: CMake Configure ──────────────────────────────
Write-Host "=== CMake Configure ===" -ForegroundColor Cyan
& "C:\msys64\mingw64\bin\cmake.exe" -G "Ninja" `
    -DCMAKE_TOOLCHAIN_FILE="$ws\toolchain-clang.cmake" `
    -DCMAKE_BUILD_TYPE=Release `
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON `
    "$ws"

if($LASTEXITCODE -ne 0){
    Write-Host "CMake configure failed!" -ForegroundColor Red
    Set-Location $ws
    exit 1
}

# ── Step 2: Ninja Build ───────────────────────────────────
Write-Host ""
Write-Host "=== Ninja Build ===" -ForegroundColor Cyan
& "C:\msys64\mingw64\bin\ninja.exe" -j4

if($LASTEXITCODE -eq 0){
    Write-Host ""
    Write-Host "Build succeeded!" -ForegroundColor Green
    # 产物输出到 build-clang\ (CMakeLists 中 CMAKE_HOST_WIN32 分支)
    Write-Host "Output files:" -ForegroundColor Yellow
    Get-ChildItem $bd -Filter "navigation_task*" -Recurse -File -ErrorAction SilentlyContinue |
        ForEach-Object { "  $($_.FullName)" }
} else {
    Write-Host "Build completed with errors." -ForegroundColor Yellow
}

Set-Location $ws
