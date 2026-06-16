# Build + flash a tab5-gba app to the M5Stack Tab5 (ESP32-P4).
#
# Usage:
#   .\tools\build_flash.ps1                              # default: gba_tab5 (mGBA interpreter)
#   .\tools\build_flash.ps1 -App gba_aot_tab5            # AOT-compiled GBA demo
#   .\tools\build_flash.ps1 -App gba_aot_tab5 -Port COM5 # override port
#   .\tools\build_flash.ps1 -App gba_aot_tab5 -NoFlash   # build only
param(
    [ValidateSet('gba_tab5', 'gba_aot_tab5')]
    [string]$App = 'gba_tab5',
    [string]$Port = "COM4",
    [switch]$NoFlash
)
$ErrorActionPreference = "Stop"

# Activate ESP-IDF v5.5.2 (shell state does not persist between calls).
. C:\Espressif\frameworks\esp-idf-v5.5.2\export.ps1

$app = Join-Path $PSScriptRoot "..\apps\$App"
if (-not (Test-Path $app)) { throw "App directory not found: $app" }
Set-Location $app

Write-Host "[build_flash] Building $App at $app" -ForegroundColor Cyan
if ($NoFlash) {
    idf.py build
} else {
    idf.py -p $Port -b 460800 build flash
}