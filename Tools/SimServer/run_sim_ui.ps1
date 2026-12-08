# Launches BldcMtrDrv SIL Studio either as a standalone desktop app window (default)
# or in a standard browser tab (-Browser).
param(
    [int]$Port = 8080,
    [switch]$Browser,
    [switch]$Rebuild
)

$ErrorActionPreference = "Stop"
$RepoRoot   = Resolve-Path (Join-Path $PSScriptRoot "..\..")
$BuildDir   = Join-Path $RepoRoot "build"
$ServerExe  = Join-Path $BuildDir "bldcmtrdrv_sim_server.exe"
$StudioExe  = Join-Path $BuildDir "bldcmtrdrv_studio.exe"
$WebDir     = Join-Path $PSScriptRoot "web"

if ($Rebuild -or -not (Test-Path $ServerExe) -or (-not $Browser -and -not (Test-Path $StudioExe))) {
    Write-Host "Building BldcMtrDrv SIL Studio targets with MinGW GCC + Ninja..." -ForegroundColor Cyan
    cmake -S $RepoRoot -B $BuildDir -G Ninja -DCMAKE_C_COMPILER=gcc
    cmake --build $BuildDir --target bldcmtrdrv_sim_server bldcmtrdrv_studio
}

if ($Browser) {
    Write-Host "Starting BldcMtrDrv SIL Studio (Browser Mode) on http://127.0.0.1:$Port ..." -ForegroundColor Green
    Start-Process "http://127.0.0.1:$Port"
    & $ServerExe --port $Port --web-dir $WebDir
} else {
    Write-Host "Launching BldcMtrDrv SIL Studio Desktop App (auto-closes server on exit)..." -ForegroundColor Green
    Start-Process -FilePath $StudioExe -ArgumentList "--port", "$Port", "--web-dir", "`"$WebDir`""
}
