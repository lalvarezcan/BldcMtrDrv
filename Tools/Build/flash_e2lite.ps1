<#
.SYNOPSIS
    Flash the standalone BldcMtrDrv RA4M1 image onto an Arduino UNO R4 Minima
    using a Renesas E2 Lite, E2 Emulator, or E1 Emulator via Renesas Flash
    Programmer CLI (rfp-cli).

.PARAMETER ImagePath
    Path to the .srec or .hex image (default: build_ra4m1/bldcmtrdrv_ra4m1.srec).

.PARAMETER Tool
    Renesas emulator tool for rfp-cli: e2l (E2 Lite, default), e2 (E2 Emulator),
    or e1 (E1 Emulator, Windows-only, requires -Interface uart on RA4M1).

.PARAMETER Interface
    Target communication interface: swd (default, E2/E2 Lite) or uart (SCI9 boot mode).

.PARAMETER RfpCli
    Path to rfp-cli.exe if not in PATH.

.PARAMETER SupplyPower
    Optional: supply 5.0 V from the emulator (default: external USB/VIN power).
#>
param(
    [string]$ImagePath = "",
    [ValidateSet("e2l", "e2", "e1")]
    [string]$Tool = "e2l",
    [ValidateSet("swd", "uart")]
    [string]$Interface = "swd",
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

Write-Host "=== Flashing RA4M1 (R7FA4M1AB3CFM) via Renesas $Tool ($Interface) ===" -ForegroundColor Cyan
Write-Host "Image : $ImagePath"
Write-Host "Tool  : $RfpCli (-tool $Tool -interface $Interface)"

$argsList = @(
    "-device", "RA",
    "-tool",   $Tool,
    "-interface", $Interface
)
if ($Interface -eq "swd") {
    $argsList += @("-speed", "4000000")
}
$argsList += @(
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
