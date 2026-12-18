# setup_new_pc.ps1 - checks (default) or installs (-Install) what the Jatayu project needs on a new Windows PC.
#   powershell -ExecutionPolicy Bypass -File .\setup_new_pc.ps1            # only CHECK and print what is missing
#   powershell -ExecutionPolicy Bypass -File .\setup_new_pc.ps1 -Install   # install what is missing (owner must approve first)
param([switch]$Install, [switch]$WithArduino)
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$missing = @()
function Check($name, $ok, $hint) { if ($ok) { Write-Host "[ok]      $name" } else { Write-Host "[MISSING] $name  -> $hint"; $script:missing += $name } }

$py = Get-Command python -ErrorAction SilentlyContinue
Check "Python 3 ($($py.Source))" ($null -ne $py) "install Python 3.11+ (python.org or: winget install Python.Python.3.12)"
Check "ssh client" ($null -ne (Get-Command ssh -ErrorAction SilentlyContinue)) "Settings > Optional features > OpenSSH Client"
Check "scp" ($null -ne (Get-Command scp -ErrorAction SilentlyContinue)) "same as ssh"
$ard = Get-Command arduino-cli -ErrorAction SilentlyContinue
if (-not $ard -and (Test-Path 'C:\Program Files\Arduino CLI\arduino-cli.exe')) { $ard = 'C:\Program Files\Arduino CLI\arduino-cli.exe' }
Check "Arduino CLI" ($null -ne $ard) "winget install ArduinoSA.CLI   (only needed for the ESP32 ground station)"
$venvPy = Join-Path $here ".venv\Scripts\python.exe"
Check "virtual environment .venv" (Test-Path $venvPy) "run with -Install"
if (Test-Path $venvPy) {
    foreach ($m in 'pymavlink','numpy','cv2','matplotlib','serial','PIL') {
        & $venvPy -c "import $m" 2>$null; Check "python package $m" ($LASTEXITCODE -eq 0) "run with -Install"
    }
}
Check "SSH key for the Pi" (Test-Path "$env:USERPROFILE\.ssh\jatayuf1_ed25519") "ssh-keygen -t ed25519 -f `"$env:USERPROFILE\.ssh\jatayuf1_ed25519`" (the owner then authorises it on the Pi)"

if (-not $Install) {
    Write-Host "`nCheck only. Missing: $($missing.Count). Ask the owner, then re-run with -Install (and -WithArduino for the ESP32 tools)."
    exit 0
}
if ($null -eq $py) { Write-Host "Install Python first (see above), then re-run."; exit 1 }
if (-not (Test-Path $venvPy)) { python -m venv (Join-Path $here ".venv") }
& $venvPy -m pip install --upgrade pip
& $venvPy -m pip install pymavlink numpy opencv-python-headless matplotlib pyserial pillow
if ($WithArduino) {
    if (-not $ard) { winget install --id ArduinoSA.CLI -e }
    $cli = if ($ard) { $ard } else { 'C:\Program Files\Arduino CLI\arduino-cli.exe' }
    & $cli core update-index
    & $cli core install esp32:esp32@3.2.0
}
Write-Host "`nDone. Next: SSH key + Pi authorisation (05_PI_SETUP_AND_COMMANDS.md), then the offline tests (04_SETUP_NEW_PC.md)."
