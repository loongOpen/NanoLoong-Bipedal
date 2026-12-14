# 部署编译产物到 Odroid 目标机
# 用法: powershell -ExecutionPolicy Bypass -File deploy.ps1
$ws = $PSScriptRoot
& "C:\msys64\usr\bin\bash.exe" -lc "cd '$($ws -replace '\\','/')' && bash deploy.sh"
