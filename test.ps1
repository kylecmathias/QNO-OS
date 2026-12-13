# Usage:
# .\test.ps1                     # Run host unit tests (Tests/Unit)
# .\test.ps1 -Filter leds        # Run a single unit test suite
# .\test.ps1 -Verbose            # Show detailed doctest output
# .\test.ps1 -Hardware           # Build on-target hardware test firmware (HwTests preset)
# .\test.ps1 -Hardware -Flash    # Build and flash hardware test firmware to UNO Q
# .\test.ps1 -Hardware -Monitor  # Build, flash, and stream serial output over SSH

param(
    [string]$Filter = "",
    [switch]$Verbose,
    [switch]$Hardware,
    [switch]$Flash,
    [switch]$Monitor
)

$ErrorActionPreference = "Stop"

if ($Hardware) {
    Write-Host "Configuring on-target hardware test firmware (HwTests)..." -ForegroundColor Cyan
    cmake --preset HwTests
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Write-Host "Building on-target hardware test firmware (HwTests)..." -ForegroundColor Cyan
    cmake --build --preset HwTests
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    if ($Flash -or $Monitor) {
        $flashArgs = @{ Preset = "HwTests" }
        if ($Monitor) { $flashArgs["Monitor"] = $true }
        & (Join-Path $PSScriptRoot "flash.ps1") @flashArgs
        exit $LASTEXITCODE
    }

    Write-Host "Hardware test firmware built at build/HwTests/QNO-OS.hex (use -Flash or -Monitor to upload to UNO Q)." -ForegroundColor Green
    exit 0
}

$BuildDir  = Join-Path $PSScriptRoot "build/UnitTests"
$SourceDir = Join-Path $PSScriptRoot "Tests/Unit"

Write-Host "Configuring host unit tests..." -ForegroundColor Cyan
cmake -S $SourceDir -B $BuildDir -G Ninja -DCMAKE_CXX_COMPILER=g++
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "Building host unit tests..." -ForegroundColor Cyan
cmake --build $BuildDir
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "Running CTest..." -ForegroundColor Cyan
$ctestArgs = @("--test-dir", $BuildDir, "--output-on-failure")
if ($Verbose) { $ctestArgs += "-V" }
if ($Filter -ne "") { $ctestArgs += @("-R", $Filter) }

ctest @ctestArgs
exit $LASTEXITCODE
