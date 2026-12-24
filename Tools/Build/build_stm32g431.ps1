<#
.SYNOPSIS
    Cross-compile BldcMtrDrv for STMicroelectronics NUCLEO-G431RB (STM32G431RBT6)
    as a standalone bare-metal image linked at flash 0x08000000.

.PARAMETER BuildType
    CMake build type: Debug | Release | RelWithDebInfo (default: Release).

.PARAMETER GateDrv
    Gate driver / SBC selection: tle9563 | discrete (default: tle9563).

.PARAMETER Clean
    Remove build_stm32g431 directory before configuring.

.PARAMETER RunHostTests
    Also build and execute the host SIL unit & integration test suite.
#>
param(
    [ValidateSet("Debug", "Release", "RelWithDebInfo")]
    [string]$BuildType = "Release",
    [ValidateSet("tle9563", "discrete")]
    [string]$GateDrv = "tle9563",
    [ValidateSet(16000, 20000, 24000)]
    [int]$PwmFreqHz = 16000,
    [switch]$Clean,
    [switch]$RunHostTests
)

$ErrorActionPreference = "Stop"

$RepoRoot  = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$BuildDir  = Join-Path $RepoRoot "build_stm32g431"
$Toolchain = Join-Path $PSScriptRoot "arm-none-eabi-stm32g431.cmake"

Write-Host "=== BldcMtrDrv Standalone NUCLEO-G431RB Build (STM32G431RBT6) ===" -ForegroundColor Cyan
Write-Host "Repo Root : $RepoRoot"
Write-Host "Build Dir : $BuildDir"
Write-Host "Build Type: $BuildType"
Write-Host "GateDrv   : $GateDrv"
Write-Host "PWM Freq  : $PwmFreqHz Hz"

if ($Clean -and (Test-Path $BuildDir)) {
    Write-Host "Cleaning $BuildDir ..."
    Remove-Item -Recurse -Force $BuildDir
}

# Auto-discover Arm GNU Toolchain if arm-none-eabi-gcc is not already in PATH
if (-not (Get-Command "arm-none-eabi-gcc" -ErrorAction SilentlyContinue)) {
    $armSearchRoots = @(
        "C:\Program Files\Arm GNU Toolchain*",
        "C:\Program Files (x86)\Arm GNU Toolchain*",
        "C:\Program Files (x86)\GNU Arm Embedded Toolchain*",
        "C:\Renesas"
    )
    foreach ($pattern in $armSearchRoots) {
        $found = Get-ChildItem -Path $pattern -Filter "arm-none-eabi-gcc.exe" -Recurse -ErrorAction SilentlyContinue |
                 Sort-Object FullName -Descending |
                 Select-Object -First 1
        if ($found) {
            $env:PATH = "$($found.DirectoryName);$env:PATH"
            Write-Host "Toolchain : $($found.DirectoryName) (auto-detected)" -ForegroundColor Yellow
            break
        }
    }
}

foreach ($tool in @("cmake", "ninja", "arm-none-eabi-gcc")) {
    if (-not (Get-Command $tool -ErrorAction SilentlyContinue)) {
        throw "Required tool '$tool' was not found in PATH."
    }
}

& cmake -S $RepoRoot -B $BuildDir -G Ninja `
    "-DCMAKE_TOOLCHAIN_FILE=$Toolchain" `
    "-DCMAKE_BUILD_TYPE=$BuildType" `
    "-DBLDCMTRDRV_PORT=stm32g431rb" `
    "-DBLDCMTRDRV_GATEDRV=$GateDrv" `
    "-DBLDCMTRDRV_BEMF_MODE=sw_xor" `
    "-DBLDCMTRDRV_BEMF_SAMPLE=ext_irq" `
    "-DBLDCMTRDRV_PWM_FREQ_HZ=$PwmFreqHz"
if ($LASTEXITCODE -ne 0) { throw "CMake configure failed ($LASTEXITCODE)." }

& cmake --build $BuildDir
if ($LASTEXITCODE -ne 0) { throw "CMake build failed ($LASTEXITCODE)." }

Write-Host ""
Write-Host "Generated firmware artifacts:" -ForegroundColor Green
foreach ($ext in @("elf", "hex", "srec", "bin", "map")) {
    $f = Join-Path $BuildDir "bldcmtrdrv_stm32g431.$ext"
    if (Test-Path $f) {
        $size = (Get-Item $f).Length
        Write-Host ("  {0,-36} ({1,8} bytes)" -f $f, $size)
    }
}

if ($RunHostTests) {
    Write-Host ""
    Write-Host "=== Running Host SIL Unit & Integration Tests ===" -ForegroundColor Cyan
    $HostBuildDir = Join-Path $RepoRoot "build"
    & cmake -S $RepoRoot -B $HostBuildDir -G Ninja "-DBLDCMTRDRV_PORT=host_sim"
    if ($LASTEXITCODE -ne 0) { throw "Host CMake configure failed." }
    & cmake --build $HostBuildDir --target bldcmtrdrv_tests
    if ($LASTEXITCODE -ne 0) { throw "Host test build failed." }
    & ctest --test-dir $HostBuildDir --output-on-failure
    if ($LASTEXITCODE -ne 0) { throw "Host unit tests failed." }
}
