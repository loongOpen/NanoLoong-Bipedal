# setup_sysroot.ps1 — 搭建 ARM64 sysroot（从 Ubuntu 20.04 arm64 .deb 包解压）
# 用于 Clang 交叉编译 aarch64-linux-gnu
#
# 用法:
#   powershell -ExecutionPolicy Bypass -File setup_sysroot.ps1

$ErrorActionPreference = "Stop"
$ws = $PSScriptRoot
$sysroot = "$ws\build\sysroot"
$dl = "$ws\build\sysroot_dl"

if (Test-Path $sysroot) {
    Write-Host "sysroot already exists at $sysroot" -ForegroundColor Yellow
    $ans = Read-Host "Recreate? (y/N)"
    if ($ans -ne 'y') { exit 0 }
    Remove-Item $sysroot -Recurse -Force
}

# ---------- 目录结构 ----------
$dirs = @(
    "$sysroot\lib\aarch64-linux-gnu",
    "$sysroot\usr\lib\aarch64-linux-gnu",
    "$sysroot\usr\lib\gcc\aarch64-linux-gnu\9",
    "$sysroot\usr\include"
)
foreach ($d in $dirs) { New-Item -ItemType Directory -Path $d -Force | Out-Null }
New-Item -ItemType Directory -Path $dl -Force | Out-Null

# ---------- .deb 包列表 (Ubuntu 20.04 focal arm64) ----------
$BASE = "http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports/pool"
$debs = @(
    # glibc 2.31
    @{ url = "$BASE/main/g/glibc/libc6_2.31-0ubuntu9.18_arm64.deb";       name = "libc6_arm64.deb" },
    @{ url = "$BASE/main/g/glibc/libc6-dev_2.31-0ubuntu9.18_arm64.deb";  name = "libc6-dev_arm64.deb" },
    # GCC 9 runtime
    @{ url = "$BASE/main/g/gcc-9/libgcc-9-dev_9.4.0-1ubuntu1~20.04.3_arm64.deb"; name = "libgcc-9-dev_arm64.deb" },
    @{ url = "$BASE/main/g/gcc-9/gcc-9-base_9.4.0-1ubuntu1~20.04.3_arm64.deb";   name = "gcc-9-base_arm64.deb" },
    # libstdc++
    @{ url = "$BASE/main/g/gcc-9/libstdc++-9-dev_9.4.0-1ubuntu1~20.04.3_arm64.deb";      name = "libstdc++-9-dev_arm64.deb" },
    # Boost
    @{ url = "$BASE/main/b/boost1.71/libboost-system1.71.0_1.71.0-6ubuntu6_arm64.deb";  name = "libboost-system_arm64.deb" },
    @{ url = "$BASE/main/b/boost1.71/libboost1.71-dev_1.71.0-6ubuntu6_arm64.deb";        name = "libboost-dev_arm64.deb" }
)

# ---------- 下载 ----------
Write-Host "=== Downloading .deb packages ===" -ForegroundColor Cyan
foreach ($d in $debs) {
    $dest = "$dl\$($d.name)"
    if (-not (Test-Path $dest)) {
        Write-Host "  Downloading $($d.name)..." -ForegroundColor Gray
        try {
            Invoke-WebRequest -Uri $d.url -OutFile $dest -TimeoutSec 60
        } catch {
            Write-Host "  WARN: Failed to download $($d.name): $_" -ForegroundColor Yellow
        }
    }
}

# ---------- 解压 .deb (ar + tar) ----------
Write-Host ""
Write-Host "=== Extracting packages ===" -ForegroundColor Cyan

function Extract-Deb {
    param([string]$debPath, [string]$targetDir)
    if (-not (Test-Path $debPath)) { return }
    $tmp = "$dl\_extract_tmp"
    if (Test-Path $tmp) { Remove-Item $tmp -Recurse -Force }
    New-Item -ItemType Directory -Path $tmp -Force | Out-Null

    # ar 解包（bsdtar 支持 ar 格式）
    Push-Location $tmp
    & "C:\msys64\mingw64\bin\bsdtar.exe" xf $debPath 2>$null
    Pop-Location

    # 解压 data.tar.*
    $dataTar = Get-ChildItem $tmp -Filter "data.tar*" | Select-Object -First 1
    if ($dataTar) {
        $ErrorActionPreference = "Continue"
        & "C:\msys64\mingw64\bin\bsdtar.exe" xf $dataTar.FullName -C $targetDir 2>$null
        $ErrorActionPreference = "Stop"
    }
    Remove-Item $tmp -Recurse -Force -ErrorAction SilentlyContinue
}

foreach ($d in $debs) {
    $debFile = "$dl\$($d.name)"
    if (Test-Path $debFile) {
        Write-Host "  Extracting $($d.name)..." -ForegroundColor Gray
        Extract-Deb -debPath $debFile -targetDir $sysroot
    }
}

# ---------- 后处理 ----------
Write-Host ""
Write-Host "=== Post-processing ===" -ForegroundColor Cyan

$libDir = "$sysroot\lib\aarch64-linux-gnu"
$usrLibDir = "$sysroot\usr\lib\aarch64-linux-gnu"
$gccLibDir = "$sysroot\usr\lib\gcc\aarch64-linux-gnu\9"

# Windows 不支持符号链接，需要手动复制
# libc.so.6 -> libc-2.31.so
$libc231 = "$libDir\libc-2.31.so"
$libcSo6 = "$libDir\libc.so.6"
if ((Test-Path $libc231) -and -not (Test-Path $libcSo6)) {
    Copy-Item $libc231 $libcSo6 -Force
    Write-Host "  libc.so.6 -> copy of libc-2.31.so" -ForegroundColor Green
}

# libc.so -> libc.so.6 (lld 不支持 GNU ld 脚本)
$libcSo = "$libDir\libc.so"
if ((Test-Path $libcSo6) -and (-not (Test-Path $libcSo) -or (Get-Item $libcSo).Length -lt 1000)) {
    Copy-Item $libcSo6 $libcSo -Force
    Write-Host "  libc.so -> copy of libc.so.6" -ForegroundColor Green
}

# ld-linux-aarch64.so.1 -> ld-2.31.so
$ld231 = "$libDir\ld-2.31.so"
$ldSo = "$libDir\ld-linux-aarch64.so.1"
if ((Test-Path $ld231) -and -not (Test-Path $ldSo)) {
    Copy-Item $ld231 $ldSo -Force
    Write-Host "  ld-linux-aarch64.so.1 -> copy of ld-2.31.so" -ForegroundColor Green
}

# CRT 对象文件：从 usr/lib 复制到 lib（链接器在 lib 目录查找）
$crtFiles = @("Scrt1.o", "crti.o", "crtn.o", "crt1.o")
foreach ($f in $crtFiles) {
    $src = "$usrLibDir\$f"
    $dst = "$libDir\$f"
    if ((Test-Path $src) -and -not (Test-Path $dst)) {
        Copy-Item $src $dst -Force
        Write-Host "  $f -> copied to lib/" -ForegroundColor Green
    }
}

# libpthread.so: 复制为 libpthread-2.31.so (Windows 不支持符号链接)
$pthreadSrc = Get-ChildItem $libDir -Filter "libpthread-*.so" | Select-Object -First 1
$pthreadDst = "$libDir\libpthread.so"
if ($pthreadSrc -and -not (Test-Path $pthreadDst)) {
    Copy-Item $pthreadSrc.FullName $pthreadDst -Force
    Write-Host "  libpthread.so -> copy of $($pthreadSrc.Name)" -ForegroundColor Green
}

# libpthread.so in usr/lib (确保链接器能找到)
$pthreadUsrSo = "$usrLibDir\libpthread.so"
if ($pthreadSrc -and -not (Test-Path $pthreadUsrSo)) {
    Copy-Item $pthreadSrc.FullName $pthreadUsrSo -Force
    Write-Host "  usr/lib/libpthread.so -> copy of $($pthreadSrc.Name)" -ForegroundColor Green
}

# libpthread.a: 删除真实静态库 (glibc 2.31 libpthread.a 引用 ld-linux 内部符号，无法静态链接)
$pthreadA = "$usrLibDir\libpthread.a"
if (Test-Path $pthreadA) {
    Remove-Item $pthreadA -Force
    Write-Host "  libpthread.a -> removed (use libpthread.so)" -ForegroundColor Green
}

# libstackchk.a: stub 提供 __stack_chk_guard / __pointer_chk_guard_local
$stackchkA = "$usrLibDir\libstackchk.a"
if (-not (Test-Path $stackchkA)) {
    $stkC = "$dl\_stackchk.c"
    Set-Content $stkC @"
unsigned long __stack_chk_guard = 0;
unsigned long __pointer_chk_guard_local = 0;
"@
    & "C:\msys64\mingw64\bin\clang.exe" --target=aarch64-linux-gnu -c $stkC -o "$dl\_stackchk.o" 2>$null
    & "C:\msys64\mingw64\bin\ar.exe" rcs $stackchkA "$dl\_stackchk.o" 2>$null
    if (Test-Path $stackchkA) { Write-Host "  libstackchk.a -> stub" -ForegroundColor Green }
}

# 验证关键文件
Write-Host ""
Write-Host "=== Verification ===" -ForegroundColor Cyan
$checks = @(
    "$libDir\libc.so",
    "$libDir\libc.so.6",
    "$libDir\libc_nonshared.a",
    "$libDir\Scrt1.o",
    "$libDir\crti.o",
    "$libDir\crtn.o",
    "$usrLibDir\libpthread.so",
    "$usrLibDir\libstackchk.a",
    "$sysroot\usr\lib\gcc\aarch64-linux-gnu\9\libgcc.a",
    "$sysroot\usr\lib\gcc\aarch64-linux-gnu\9\crtbeginS.o",
    "$sysroot\usr\lib\gcc\aarch64-linux-gnu\9\crtendS.o"
)
$allOk = $true
foreach ($f in $checks) {
    if (Test-Path $f) {
        Write-Host "  [OK] $($f.Replace($sysroot, 'sysroot'))" -ForegroundColor Green
    } else {
        Write-Host "  [MISSING] $($f.Replace($sysroot, 'sysroot'))" -ForegroundColor Red
        $allOk = $false
    }
}

Write-Host ""
if ($allOk) {
    Write-Host "sysroot setup complete! Ready to build." -ForegroundColor Green
} else {
    Write-Host "Some files are missing. You may need to manually download/extract the missing packages." -ForegroundColor Yellow
    Write-Host "Check your network connection and try again." -ForegroundColor Yellow
}
