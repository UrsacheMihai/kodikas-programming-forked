param(
    [switch]$NoOpenNotepad
)

$ErrorActionPreference = "Continue"

$ScrcpyDir = "C:\Users\Mihai\Downloads\scrcpy-win64-v5.0.1\scrcpy-win64-v5.0.1"
$AdbExe    = Join-Path $ScrcpyDir "adb.exe"
$WifiHub   = "192.168.43.1:5555"
$RemoteFile = "/sdcard/config/calibration_dump.txt"
$LocalDir  = "c:\kodi\sdcard\config"
$LocalFile = Join-Path $LocalDir "calibration_dump.txt"

if (-not (Test-Path $AdbExe)) {
    $cmd = Get-Command adb.exe -ErrorAction SilentlyContinue
    if ($null -ne $cmd) {
        $AdbExe = $cmd.Source
    } else {
        Write-Host "[ERROR] adb.exe not found at '$AdbExe' or on PATH." -ForegroundColor Red
        exit 1
    }
}

Write-Host "=== [1/4] Checking ADB connection to Control Hub ===" -ForegroundColor Cyan
& $AdbExe disconnect | Out-Null

$devicesOut = (& $AdbExe devices) -join "`n"
if ($devicesOut -notmatch "(?m)^\S+\s+device\s*$") {
    Write-Host "No USB Control Hub detected; trying Control Hub Wi-Fi ($WifiHub)..." -ForegroundColor Yellow
    & $AdbExe connect $WifiHub
    Start-Sleep -Seconds 1
    $devicesOut = (& $AdbExe devices) -join "`n"
}

& $AdbExe devices
if ($devicesOut -notmatch "(?m)^\S+\s+device\s*$") {
    Write-Host "`n[ERROR] Control Hub is not connected via USB-C or Control Hub Wi-Fi ($WifiHub)!" -ForegroundColor Red
    Write-Host "Plug USB-C into the Control Hub OR connect Windows Wi-Fi to your robot network, then re-run." -ForegroundColor Yellow
    exit 1
}

Write-Host "`n=== [2/4] Verifying $RemoteFile on Control Hub ===" -ForegroundColor Cyan
& $AdbExe shell ls -la $RemoteFile
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] $RemoteFile not found on Control Hub! Press OPTIONS in CalibrationOpMode first." -ForegroundColor Red
    exit 1
}

Write-Host "`n=== [3/4] Pulling $RemoteFile to $LocalFile ===" -ForegroundColor Cyan
New-Item -ItemType Directory -Force -Path $LocalDir | Out-Null
& $AdbExe pull $RemoteFile $LocalFile
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] adb pull failed with exit code $LASTEXITCODE" -ForegroundColor Red
    exit 1
}

Write-Host "`n=== [4/4] Calibration Dump Contents ===" -ForegroundColor Green
Get-Content -Raw $LocalFile

if (-not $NoOpenNotepad) {
    Start-Process notepad.exe -ArgumentList $LocalFile
}
