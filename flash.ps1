# Usage: 
# .\flash.ps1  #
# .\flash.ps1 -Build
# .\flash.ps1 -Preset Release -Build


param(
    [ValidateSet("Debug", "Release")]
    [string]$Preset = "Debug",

    [switch]$Build
)

$ErrorActionPreference = "Stop"

$UNOQ_USER       = "arduino"
$UNOQ_IP         = "10.0.0.148"
$UNOQ_PORT       = 22
$REMOTE_DIR      = "/tmp"

$OPENOCD_DIR     = "/opt/openocd"
$OPENOCD_CFG     = "openocd_gpiod.cfg"

$PROJECT_NAME    = "QNO-OS"
$FLASH_BASE_ADDR = "0x08000000" 

if ($Build) {
    Write-Host "[1/3] Building preset '$Preset'..." -ForegroundColor Cyan
    cmake --build --preset $Preset
    if ($LASTEXITCODE -ne 0) {
        throw "Build failed with exit code $LASTEXITCODE."
    }
}

$buildDir = Join-Path $PSScriptRoot "build\$Preset"
$hexPath  = Join-Path $buildDir "$PROJECT_NAME.hex"
$elfPath  = Join-Path $buildDir "$PROJECT_NAME.elf"
$binPath  = Join-Path $buildDir "$PROJECT_NAME.bin"

if (Test-Path $hexPath) {
    $localFile = $hexPath
    $addrArg   = ""
} elseif (Test-Path $elfPath) {
    $localFile = $elfPath
    $addrArg   = ""
} elseif (Test-Path $binPath) {
    $localFile = $binPath
    $addrArg   = " $FLASH_BASE_ADDR"
} else {
    throw "No firmware found in '$buildDir'. Run 'cmake --build --preset $Preset' first."
}

$fileName   = Split-Path $localFile -Leaf
$remotePath = "$REMOTE_DIR/$fileName"
$sshTarget  = "${UNOQ_USER}@${UNOQ_IP}"

Write-Host "Uploading '$fileName' to ${sshTarget}:${remotePath} (port $UNOQ_PORT)..." -ForegroundColor Cyan
scp -P $UNOQ_PORT $localFile "${sshTarget}:${remotePath}"
if ($LASTEXITCODE -ne 0) {
    throw "SCP upload failed with exit code $LASTEXITCODE."
}

Write-Host "Flashing STM32U585 via OpenOCD..." -ForegroundColor Cyan
$openocdCmd = "$OPENOCD_DIR/bin/openocd -s $OPENOCD_DIR -f $OPENOCD_CFG -c 'reset_config srst_only srst_push_pull; program $remotePath$addrArg verify reset exit' && rm -f $remotePath"

ssh -p $UNOQ_PORT $sshTarget $openocdCmd
if ($LASTEXITCODE -ne 0) {
    throw "OpenOCD flash failed with exit code $LASTEXITCODE."
}

Write-Host "Flash complete and MCU reset!" -ForegroundColor Green
