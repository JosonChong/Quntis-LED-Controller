# Release build (MSVC toolchain, see rust-toolchain.toml).
$env:Path = "$env:USERPROFILE\.cargo\bin;$env:Path"
Set-Location $PSScriptRoot
cargo build --release
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Get-Item target\release\quntis-bridge.exe | Select-Object Name, @{n="KB"; e={[math]::Round($_.Length / 1KB)}}

# Install next to config.ini (the startup entry runs it from there)
$dest = Join-Path $PSScriptRoot "..\quntis_bridge\quntis-bridge.exe"
try {
    Copy-Item target\release\quntis-bridge.exe $dest -Force -ErrorAction Stop
    "Installed to $((Resolve-Path $dest).Path)"
} catch {
    "Not installed: quit the running bridge first (tray icon > Quit), then run this again."
}
