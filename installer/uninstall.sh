#!/bin/sh
# Remove Rig Kontrol 3: the driver, the MIDI helper and RK3 Mapper. The mapping
# in ~/.config/rk3 is kept.
#   sudo "/Library/Application Support/RigKontrol3/uninstall.sh"
[ "$(id -u)" -eq 0 ] || { echo "Run this with sudo." >&2; exit 1; }
uid=$(stat -f %u /dev/console)
[ "$uid" -ne 0 ] && launchctl bootout "gui/$uid/dev.cuza.rk3.midihelper" 2>/dev/null
rm -f /Library/LaunchAgents/dev.cuza.rk3.midihelper.plist
rm -rf /Library/Audio/Plug-Ins/HAL/RigKontrol3.driver
rm -rf "/Applications/RK3 Mapper.app"
rm -rf "/Library/Application Support/RigKontrol3"
pkgutil --forget dev.cuza.rk3 >/dev/null 2>&1
# coreaudiod has to restart to drop the device. See installer/scripts/postinstall
# for why AirPlayXPCHelper is restarted with it.
killall coreaudiod 2>/dev/null
killall -9 AirPlayXPCHelper 2>/dev/null
echo "Rig Kontrol 3 removed."
