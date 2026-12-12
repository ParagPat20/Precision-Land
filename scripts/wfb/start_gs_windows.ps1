# Start the WFB-ng ground station on this Windows PC (WSL2 + RTL8812EU over usbipd).
#
#   powershell -ExecutionPolicy Bypass -File scripts\wfb\start_gs_windows.ps1
#
# What it does:
#   1. checks WSL uses mirrored networking (NAT mode drops ~9% of the video packets)
#   2. copies the link scripts from this repo into WSL (/opt/wfb)
#   3. keeps WSL running and attaches the Wi-Fi card (follows it to any USB port)
#   4. runs the ground station and restarts it if it stops
# Then open QGroundControl: video on UDP 5600, MAVLink on UDP 14550.
# Drone WebTools over the radio link: http://localhost:8765
# Stop with Ctrl+C (the card stays attached; `usbipd detach --hardware-id 0bda:a81a` releases it).

# Not 'Stop': Windows PowerShell 5.1 turns usbipd's informational stderr lines into fatal errors.
# Each step checks its own result instead.
$ErrorActionPreference = 'Continue'
$Distro = 'Ubuntu-24.04'
$HardwareId = '0bda:a81a'
$Usbipd = 'C:\Program Files\usbipd-win\usbipd.exe'
$RepoWfb = $PSScriptRoot

function Invoke-Wsl([string]$Command) {
    # --exec skips WSL's own shell, which would otherwise expand the $variables first.
    (& wsl.exe -d $Distro -u root --exec bash -c $Command) -replace "`0", ''
}

# 1. Mirrored networking.
$cfg = Join-Path $env:USERPROFILE '.wslconfig'
if (-not ((Test-Path $cfg) -and (Select-String -Path $cfg -Pattern '^\s*networkingMode\s*=\s*mirrored' -Quiet))) {
    Write-Warning "$cfg does not set networkingMode=mirrored; video will lose packets. Add:`n[wsl2]`nnetworkingMode=mirrored`nthen run: wsl --shutdown"
}

# 2. Link scripts from the repo (line endings fixed; the driver 8812eu.ko stays in /opt/wfb).
$wslRepo = (& wsl.exe -d $Distro -u root --exec wslpath -a ($RepoWfb -replace '\\', '/')) -replace "`0", ''
Invoke-Wsl "mkdir -p /opt/wfb && for f in wfb_gs.sh wfb_link.conf mavlink_relay.py wfb_stats.py tcp_forward.py; do tr -d '\r' < '$wslRepo'/`$f > /opt/wfb/`$f.new && mv -f /opt/wfb/`$f.new /opt/wfb/`$f; done; chmod +x /opt/wfb/*.sh /opt/wfb/*.py; test -f /opt/wfb/8812eu.ko || echo 'MISSING /opt/wfb/8812eu.ko (driver)'; test -r /etc/wfb/gs.key || echo 'MISSING /etc/wfb/gs.key'"

# 3. Keep WSL up (usbipd can only attach to a running distro), then attach the card.
$keepAlive = Start-Process wsl.exe -ArgumentList "-d $Distro -u root --exec sleep infinity" -WindowStyle Hidden -PassThru
Start-Sleep -Seconds 3
# usbipd can still report "Attached" to a WSL instance that no longer exists (after a restart
# or wsl --shutdown), so release the card first and judge success from inside WSL.
& $Usbipd detach --hardware-id $HardwareId 2>$null | Out-Null
Start-Sleep -Seconds 2
$attach = Start-Process $Usbipd -ArgumentList "attach --wsl --hardware-id $HardwareId --auto-attach" -WindowStyle Hidden -PassThru
Write-Host "Waiting for the Wi-Fi card ($HardwareId) to appear inside WSL..."
$attached = $false
for ($i = 0; $i -lt 30; $i++) {
    if ((Invoke-Wsl "grep -qi '^PRODUCT=bda/a81a' /sys/bus/usb/devices/*/uevent 2>/dev/null && echo yes") -match 'yes') { $attached = $true; break }
    Start-Sleep -Seconds 1
}
if ($attached) { Write-Host "Card attached." }
else { Write-Warning "Card not in WSL. Is it plugged in, and shared once with (admin): usbipd bind --hardware-id $HardwareId" }

# 4. Ground station, restarted whenever it exits.
try {
    while ($true) {
        Write-Host "[$(Get-Date -Format HH:mm:ss)] starting ground station"
        & wsl.exe -d $Distro -u root --exec bash /opt/wfb/wfb_gs.sh |
            Where-Object { $_ -notmatch '^\d+\s+(PKT|RX_ANT|TX_ANT)\s' } |
            ForEach-Object { ($_ -replace "`0", '') }
        Write-Host "[$(Get-Date -Format HH:mm:ss)] ground station stopped; resetting the card and restarting"
        # A stalled card only recovers after a fresh USB attach (the script reloads the driver).
        Invoke-Wsl "rmmod 8812eu 2>/dev/null; true" | Out-Null
        & $Usbipd detach --hardware-id $HardwareId 2>$null | Out-Null
        for ($i = 0; $i -lt 20; $i++) {
            Start-Sleep -Seconds 1
            if ((Invoke-Wsl "grep -qi '^PRODUCT=bda/a81a' /sys/bus/usb/devices/*/uevent 2>/dev/null && echo yes") -match 'yes') { break }
            if ($i -eq 5) { & $Usbipd attach --wsl --hardware-id $HardwareId 2>$null | Out-Null }
        }
    }
}
finally {
    foreach ($p in @($attach, $keepAlive)) { if ($p -and -not $p.HasExited) { $p.Kill() } }
}
