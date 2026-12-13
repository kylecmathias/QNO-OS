# Usage:
# .\flash.ps1
# .\flash.ps1 -Build
# .\flash.ps1 -Preset Release -Build
# .\flash.ps1 -Preset HwTests -Build -Monitor

param(
    [ValidateSet("Debug", "Release", "HwTests")]
    [string]$Preset = "Debug",

    [switch]$Build,
    [switch]$Monitor
)

$ErrorActionPreference = "Stop"

$UNOQ_USER       = "arduino"
$UNOQ_IP         = "10.0.0.148"
$UNOQ_PORT       = 22
$REMOTE_DIR      = "/tmp"
$SERIAL_DEV      = "/dev/ttyHS1"
$SERIAL_BAUD     = 115200
$ROUTER_MON_PORT = 7500

$OPENOCD_DIR     = "/opt/openocd"
$OPENOCD_CFG     = "openocd_gpiod.cfg"

$PROJECT_NAME    = "QNO-OS"
$FLASH_BASE_ADDR = "0x08000000"

if ($Build) {
    $ninjaFile = Join-Path $PSScriptRoot "build\$Preset\build.ninja"
    if (-not (Test-Path $ninjaFile)) {
        Write-Host "[0/3] Configuring preset '$Preset'..." -ForegroundColor Cyan
        cmake --preset $Preset
        if ($LASTEXITCODE -ne 0) {
            throw "Configure failed with exit code $LASTEXITCODE."
        }
    }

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

if ($Monitor) {
    $peerLocal = Join-Path $PSScriptRoot "Tests\Hardware\bridge_peer.py"
    $peerRemote = "$REMOTE_DIR/qno_bridge_peer.py"
    $useBridgePeer = ($Preset -eq "HwTests") -and (Test-Path $peerLocal)
    if ($useBridgePeer) {
        Write-Host "Uploading Linux Bridge test peer to ${sshTarget}:${peerRemote}..." -ForegroundColor Cyan
        scp -P $UNOQ_PORT $peerLocal "${sshTarget}:${peerRemote}"
        if ($LASTEXITCODE -ne 0) {
            throw "SCP upload of bridge_peer.py failed with exit code $LASTEXITCODE."
        }
    }

    $railPeerLocal = Join-Path $PSScriptRoot "Tests\Hardware\rail_peer.py"
    $railPeerRemote = "$REMOTE_DIR/qno_rail_peer.py"
    $useRailPeer = ($Preset -eq "HwTests") -and (Test-Path $railPeerLocal)
    if ($useRailPeer) {
        Write-Host "Uploading Linux Rail SPI3 test peer to ${sshTarget}:${railPeerRemote}..." -ForegroundColor Cyan
        scp -P $UNOQ_PORT $railPeerLocal "${sshTarget}:${railPeerRemote}"
        if ($LASTEXITCODE -ne 0) {
            throw "SCP upload of rail_peer.py failed with exit code $LASTEXITCODE."
        }
    }

    Write-Host "Flashing STM32U585 via OpenOCD (holding reset until serial monitor attaches)..." -ForegroundColor Cyan
    $flashCmd = "$OPENOCD_DIR/bin/openocd -s $OPENOCD_DIR -f $OPENOCD_CFG -c 'reset_config srst_only srst_push_pull; program $remotePath$addrArg verify exit' && rm -f $remotePath"
    ssh -p $UNOQ_PORT $sshTarget $flashCmd
    if ($LASTEXITCODE -ne 0) {
        throw "OpenOCD flash failed with exit code $LASTEXITCODE."
    }

    Write-Host "Attaching to UNO Q console (auto-detecting arduino-router port $ROUTER_MON_PORT vs raw $SERIAL_DEV) and resetting STM32... (Ctrl+C to exit)" -ForegroundColor Green
    $resetBg = "(sleep 0.3; $OPENOCD_DIR/bin/openocd -s $OPENOCD_DIR -f $OPENOCD_CFG -c 'reset_config srst_only srst_push_pull; init; reset run; shutdown' >/dev/null 2>&1) &"
    $peerSetup = ""
    if ($useBridgePeer) {
        $peerSetup += "python3 -u $peerRemote & BRIDGE_PID=`$!; "
    }
    if ($useRailPeer) {
        $peerSetup += "if systemctl is-active --quiet qno-raild 2>/dev/null; then python3 -u $railPeerRemote & RAIL_PID=`$!; fi; "
    }
    if ($useBridgePeer -or $useRailPeer) {
        $peerSetup += "trap 'kill `$BRIDGE_PID `$RAIL_PID 2>/dev/null; rm -f $peerRemote $railPeerRemote' EXIT INT TERM; sleep 0.3; "
    }
    $pyClient = 'import os,select,socket,sys,time; h=sys.argv[1]; p=int(sys.argv[2]); fi=sys.stdin.fileno(); fo=sys.stdout.fileno(); exec("while True:\n try:\n  s=socket.create_connection((h,p),timeout=2)\n  while True:\n   r,_,_=select.select([s,fi],[],[])\n   if s in r:\n    d=s.recv(4096)\n    if not d: break\n    os.write(fo,d)\n   if fi in r:\n    d=os.read(fi,1024)\n    if not d: sys.exit(0)\n    s.sendall(d)\n  s.close()\n except OSError:\n  time.sleep(0.1)\n")'
    $pyB64 = [Convert]::ToBase64String([System.Text.Encoding]::UTF8.GetBytes($pyClient))
    $monitorCmd = "if systemctl is-active --quiet arduino-router 2>/dev/null; then " +
                  "echo '[QNO Monitor] arduino-router is active -> attaching to Bridge Monitor TCP 127.0.0.1:$ROUTER_MON_PORT'; " +
                  $peerSetup +
                  "$resetBg " +
                  "python3 -u -c 'import base64,sys; exec(base64.b64decode(sys.argv[3]).decode())' 127.0.0.1 $ROUTER_MON_PORT $pyB64; " +
                  "else " +
                  "rm -f $peerRemote 2>/dev/null; " +
                  "echo '[QNO Monitor] arduino-router stopped -> attaching to raw UART $SERIAL_DEV ($SERIAL_BAUD baud, RTS/CTS)'; " +
                  "if [ ! -e $SERIAL_DEV ]; then echo 'ERROR: $SERIAL_DEV not found on UNO Q'; exit 1; fi; " +
                  "stty -F $SERIAL_DEV $SERIAL_BAUD cs8 -cstopb -parenb crtscts raw -echo; " +
                  "$resetBg " +
                  "cat $SERIAL_DEV; " +
                  "fi"
    ssh -t -p $UNOQ_PORT $sshTarget $monitorCmd
} else {
    Write-Host "Flashing STM32U585 via OpenOCD..." -ForegroundColor Cyan
    $openocdCmd = "$OPENOCD_DIR/bin/openocd -s $OPENOCD_DIR -f $OPENOCD_CFG -c 'reset_config srst_only srst_push_pull; program $remotePath$addrArg verify reset exit' && rm -f $remotePath"
    ssh -p $UNOQ_PORT $sshTarget $openocdCmd
    if ($LASTEXITCODE -ne 0) {
        throw "OpenOCD flash failed with exit code $LASTEXITCODE."
    }
    Write-Host "Flash complete and MCU reset!" -ForegroundColor Green
}
