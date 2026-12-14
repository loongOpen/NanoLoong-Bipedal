# setup_sysroot.ps1 — 准备 ARM64 sysroot (首次 Windows 交叉编译前运行一次)
#
# sysroot 包含 ARM64 (Ubuntu 20.04 / glibc 2.31) 的系统头文件和库:
#   - glibc 2.31 (libc / libc_nonshared / libm / librt ...)
#   - libstdc++ (GCC 9)
#   - libpthread (glibc 2.31, 由 ld-linux 运行时提供)
#   - libstackchk.a (stub, 提供 __stack_chk_guard, 运行时被 ld-linux 覆盖)
#
# 默认从已验证的 hardware_task_usbcan_o 项目复制; 也可用 -Src 指定其他来源,
# 或 -FromDevice <user@host> 直接从目标设备拉取。
#
# 安装位置: build-clang\sysroot (与交叉编译构建目录/产物统一在 build-clang\)
#
# 用法:
#   powershell -ExecutionPolicy Bypass -File setup_sysroot.ps1
#   powershell -ExecutionPolicy Bypass -File setup_sysroot.ps1 -Src D:\some\sysroot
#   powershell -ExecutionPolicy Bypass -File setup_sysroot.ps1 -FromDevice odroid@192.168.1.100

param(
    [string]$Src = "",
    [string]$FromDevice = ""
)

$ws  = $PSScriptRoot
$dst = "$ws\build-clang\sysroot"

# ── 来源检查 ──────────────────────────────────────────────
if($FromDevice -ne ""){
    Write-Host "=== 从目标设备拉取 sysroot: $FromDevice ===" -ForegroundColor Cyan
    New-Item -ItemType Directory -Path $dst -Force | Out-Null
    # 依赖库 + GCC 运行时 + 系统头文件 (Ubuntu 20.04 arm64)
    & scp -r `
        "${FromDevice}:/lib/aarch64-linux-gnu/libc.so.6" `
        "${FromDevice}:/lib/aarch64-linux-gnu/libc-2.31.so" `
        "${FromDevice}:/lib/aarch64-linux-gnu/libm.so.6" `
        "${FromDevice}:/lib/aarch64-linux-gnu/libpthread.so.0" `
        "${FromDevice}:/lib/aarch64-linux-gnu/ld-linux-aarch64.so.1" `
        "${FromDevice}:/usr/lib/aarch64-linux-gnu/libstdc++.so.6" `
        "${FromDevice}:/usr/lib/aarch64-linux-gnu/libgcc_s.so.1" `
        "$dst\"
    if($LASTEXITCODE -ne 0){ Write-Host "scp 失败!" -ForegroundColor Red; exit 1 }
    Write-Host "完成 (仅拉取了运行库, 头文件与静态库建议改用 -Src 从本地完整 sysroot 复制)" -ForegroundColor Yellow
    exit 0
}

if($Src -eq ""){
    # 默认来源: 同级的 hardware_task_usbcan_o 项目
    $Src = "$ws\..\hardware_task_usbcan_o\build\sysroot"
}
$Src = [System.IO.Path]::GetFullPath($Src)

if(-not (Test-Path "$Src\usr\lib\aarch64-linux-gnu\libc.so.6")){
    Write-Host "错误: sysroot 来源无效: $Src" -ForegroundColor Red
    Write-Host "  未找到 usr\lib\aarch64-linux-gnu\libc.so.6"
    Write-Host "  请用 -Src 指定一个完整的 ARM64 sysroot 目录,"
    Write-Host "  或从目标设备 (Ubuntu 20.04 arm64) 打包拉取后解压。"
    exit 1
}

# ── 复制 ──────────────────────────────────────────────────
Write-Host "=== 复制 sysroot ===" -ForegroundColor Cyan
Write-Host "  来源: $Src"
Write-Host "  目标: $dst"
New-Item -ItemType Directory -Path "$ws\build-clang" -Force | Out-Null

# robocopy: /E 递归, /MT 多线程, /NFL /NDL 减少输出, /NP 无进度条
# 返回码 >= 8 才是失败 (1=有文件复制, 2=有多余文件, 3=两者皆有)
& robocopy $Src $dst /E /MT:16 /NFL /NDL /NP /R:2 /W:1
if($LASTEXITCODE -ge 8){
    Write-Host "robocopy 失败, 错误码: $LASTEXITCODE" -ForegroundColor Red
    exit 1
}

# ── 验证关键文件 ──────────────────────────────────────────
$checks = @(
    "usr\lib\aarch64-linux-gnu\libc.so.6",
    "usr\lib\aarch64-linux-gnu\libc_nonshared.a",
    "usr\lib\aarch64-linux-gnu\libstackchk.a",
    "usr\lib\aarch64-linux-gnu\libstdc++.so.6",
    "usr\lib\gcc\aarch64-linux-gnu\9\crtbegin.o",
    "usr\include\stdio.h"
)
$ok = $true
foreach($c in $checks){
    if(Test-Path "$dst\$c"){ Write-Host "  [OK] $c" -ForegroundColor Green }
    else{ Write-Host "  [缺失] $c" -ForegroundColor Red; $ok = $false }
}

if($ok){
    Write-Host ""
    Write-Host "sysroot 准备完成! 现在可以运行:" -ForegroundColor Green
    Write-Host "  powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1"
} else {
    Write-Host ""
    Write-Host "sysroot 不完整, 请检查来源目录。" -ForegroundColor Red
    exit 1
}
