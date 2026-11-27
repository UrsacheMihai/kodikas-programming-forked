$ErrorActionPreference = "Continue"

$ScrcpyDir = "C:\Users\Mihai\Downloads\scrcpy-win64-v5.0.1\scrcpy-win64-v5.0.1"
$AdbExe    = Join-Path $ScrcpyDir "adb.exe"
$RepoDir   = "c:\kodi\kodikas-programming-forked"
$SdcardSrc = "c:\kodi\sdcard\."
$WifiHub   = "192.168.43.1:5555"

$env:PATH      = "$ScrcpyDir;$env:PATH"
$env:JAVA_HOME = "C:\Program Files\Android\Android Studio\jbr"

Write-Host "=== [1/4] Checking ADB connection to Control Hub ===" -ForegroundColor Cyan
if (-not (Test-Path $AdbExe)) {
    Write-Host "[ERROR] adb.exe not found at: $AdbExe" -ForegroundColor Red
    exit 1
}

# Clear any stale 'offline' Wi-Fi sessions so USB or fresh Wi-Fi never collides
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
    Write-Host "`n[ERROR] Control Hub is not connected via USB-C or Control Hub Wi-Fi (192.168.43.1)!" -ForegroundColor Red
    Write-Host "Plug USB-C into the Control Hub OR connect Windows Wi-Fi to your robot network, then re-run." -ForegroundColor Yellow
    exit 1
}

Write-Host "`n=== [2/4] Pushing c:\kodi\sdcard to Control Hub /sdcard/ ===" -ForegroundColor Cyan
& $AdbExe push $SdcardSrc /sdcard/
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] adb push to /sdcard/ failed with exit code $LASTEXITCODE" -ForegroundColor Red
    exit 1
}

Write-Host "`n=== [3/4] Verifying /sdcard/config and /sdcard/limelight on Control Hub ===" -ForegroundColor Cyan
& $AdbExe shell ls -la /sdcard/config /sdcard/limelight
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] adb shell verification of /sdcard/ failed with exit code $LASTEXITCODE" -ForegroundColor Red
    exit 1
}

Write-Host "`n=== [4/4] Running Unit Tests & Flashing APK (testDebugUnitTest installDebug) ===" -ForegroundColor Cyan
Set-Location $RepoDir
& .\gradlew.bat testDebugUnitTest installDebug
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] Gradle testDebugUnitTest installDebug failed with exit code $LASTEXITCODE" -ForegroundColor Red
    exit 1
}

Write-Host "`n==================================================================" -ForegroundColor Green
Write-Host " SUCCESS! /sdcard/ pushed, unit tests passed, and APK installed!" -ForegroundColor Green
Write-Host " Next: On Driver Station -> TeleOp -> 'Kodi Calibration & Inspector'" -ForegroundColor Green
Write-Host "       Press INIT, then START, and check MissingHw = NONE!" -ForegroundColor Green
Write-Host "==================================================================" -ForegroundColor Green
