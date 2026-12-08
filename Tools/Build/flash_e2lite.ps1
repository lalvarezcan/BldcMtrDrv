<#
.SYNOPSIS
    Flash the standalone BldcMtrDrv RA4M1 image onto an Arduino UNO R4 Minima
    using a Renesas E2 Lite debugger via Renesas Flash Programmer CLI (rfp-cli).

.PARAMETER ImagePath
    Path to the .srec or .hex image (default: build_ra4m1/bldcmtrdrv_ra4m1.srec).

.PARAMETER RfpCli
    Path to rfp-cli.exe if not in PATH.

.PARAMETER SupplyPower
    Optional: supply 3.3 V / 5.0 V from E2 Lite (default: external USB/VIN power).
#>
param(
    [string]$ImagePath = "",
    [string]$RfpCli = "rfp-cli",
    [switch]$SupplyPower
)

$ErrorActionPreference = "Stop"

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
if ([string]::IsNullOrWhiteSpace($ImagePath)) {
    $ImagePath = Join-Path $RepoRoot "build_ra4m1\bldcmtrdrv_ra4m1.srec"
}

if (-not (Test-Path $ImagePath)) {
    throw "Firmware image not found: $ImagePath. Run Tools\Build\build_ra4m1.ps1 first."
}

# Locate rfp-cli if not directly in PATH
if (-not (Get-Command $RfpCli -ErrorAction SilentlyContinue)) {
    $candidates = @(
        "C:\Program Files (x86)\Renesas Electronics\Programming Tools\Renesas Flash Programmer V3.18\rfp-cli.exe",
        "C:\Program Files (x86)\Renesas Electronics\Programming Tools\Renesas Flash Programmer V3.17\rfp-cli.exe",
        "C:\Program Files (x86)\Renesas Electronics\Programming Tools\Renesas Flash Programmer V3.16\rfp-cli.exe",
        "C:\Program Files (x86)\Renesas Electronics\Programming Tools\Renesas Flash Programmer V3.15\rfp-cli.exe"
    )
    $found = $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
    if ($found) {
        $RfpCli = $found
    } else {
        throw "rfp-cli not found in PATH. Install Renesas Flash Programmer (RFP) or pass -RfpCli <path>."
    }
}

Write-Host "=== Flashing RA4M1 (R7FA4M1AB3CFM) via Renesas E2 Lite (SWD) ===" -ForegroundColor Cyan
Write-Host "Image : $ImagePath"
Write-Host "Tool  : $RfpCli"

$argsList = @(
    "-device", "RA",
    "-tool",   "e2l",
    "-interface", "swd",
    "-speed",  "4000000",
    "-erase",
    "-program",
    "-verify",
    "-file",   $ImagePath,
    "-run"
)

if ($SupplyPower) {
    $argsList += @("-power", "5.0")
}

& $RfpCli @argsList
if ($LASTEXITCODE -ne 0) {
    throw "Renesas Flash Programmer failed with exit code $LASTEXITCODE."
}

Write-Host "Flashing and verification succeeded. Target is running from 0x00000000." -ForegroundColor Green
