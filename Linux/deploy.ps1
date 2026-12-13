# Usage:
# .\Linux\deploy.ps1

param(
    [string]$HostIp = "10.0.0.148",
    [string]$User = "arduino",
    [int]$Port = 22
)

$ErrorActionPreference = "Stop"

$linuxDir = $PSScriptRoot
$sshTarget = "${User}@${HostIp}"
$remoteDir = "/tmp/qno-rail-src"

Write-Host "[1/3] Uploading Linux Rail stack to ${sshTarget}:${remoteDir}..." -ForegroundColor Cyan
ssh -t -p $Port $sshTarget "sudo rm -rf $remoteDir && mkdir -p $remoteDir"
if ($LASTEXITCODE -ne 0) { throw "Failed to prepare remote directory." }

scp -r -P $Port "$linuxDir\Makefile" "$linuxDir\install.sh" "$linuxDir\protocol" "$linuxDir\qno-raild" "$linuxDir\qno-rail" "${sshTarget}:${remoteDir}/"
if ($LASTEXITCODE -ne 0) { throw "SCP upload failed." }

Write-Host "[2/3] Building and installing qno-raild, libqnorail.so, and qno_rail Python package..." -ForegroundColor Cyan
$remoteCmd = "sed -i 's/\r$//' $remoteDir/install.sh $remoteDir/qno-raild/qno-raild.service && sudo bash $remoteDir/install.sh && sudo rm -rf $remoteDir"
ssh -t -p $Port $sshTarget $remoteCmd
if ($LASTEXITCODE -ne 0) { throw "Remote build/install failed." }

Write-Host "[3/3] Verifying Python import on UNO Q..." -ForegroundColor Cyan
'import qno_rail; print("qno_rail import OK ->", qno_rail.__file__)' | ssh -p $Port $sshTarget "python3 -"
if ($LASTEXITCODE -ne 0) { throw "Python verification failed." }

Write-Host "Deploy complete! qno-raild is active and enabled on boot." -ForegroundColor Green
