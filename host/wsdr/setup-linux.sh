#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# One-time Linux setup for the Wi-Fi adapter source (run with sudo):
#  1. a udev rule so the logged-in user can open the adapters with libusb
#     (uaccess; numbered 70 so it runs before 73-seat-late.rules applies it);
#  2. a blacklist of the kernel's rtw88_8822bu / 8822cu drivers, which claim
#     the adapter on every plug and re-enumeration. Only these per-chip USB
#     modules are listed: other Wi-Fi (an Intel card, for example) is not
#     affected. Undo with: sudo host/wsdr/setup-linux.sh --remove
set -euo pipefail
RULES=/etc/udev/rules.d/70-openvrx-wsdr.rules
BLACKLIST=/etc/modprobe.d/openvrx-wsdr-blacklist.conf
MODS=(rtw88_8822bu rtw88_8822cu)
[ "$(id -u)" = 0 ] || { echo "run with sudo" >&2; exit 1; }

if [ "${1:-}" = "--remove" ]; then
    rm -f "$RULES" "$BLACKLIST"
    udevadm control --reload
    echo "removed; replug the adapter (the kernel driver takes it again)"
    exit 0
fi

cat > "$RULES" <<'EOF'
# OpenVRX Wi-Fi adapter source (host/wsdr): user access for libusb.
# Realtek RTL8812BU / CU / EU and TP-Link's RTL8812BU (Archer T3U, T3U Plus, T4U v3).
SUBSYSTEM=="usb", ATTRS{idVendor}=="0bda", ATTRS{idProduct}=="b812", TAG+="uaccess", MODE="0660"
SUBSYSTEM=="usb", ATTRS{idVendor}=="0bda", ATTRS{idProduct}=="c812", TAG+="uaccess", MODE="0660"
SUBSYSTEM=="usb", ATTRS{idVendor}=="0bda", ATTRS{idProduct}=="a81a", TAG+="uaccess", MODE="0660"
SUBSYSTEM=="usb", ATTRS{idVendor}=="2357", ATTRS{idProduct}=="012d", TAG+="uaccess", MODE="0660"
SUBSYSTEM=="usb", ATTRS{idVendor}=="2357", ATTRS{idProduct}=="0138", TAG+="uaccess", MODE="0660"
SUBSYSTEM=="usb", ATTRS{idVendor}=="2357", ATTRS{idProduct}=="0115", TAG+="uaccess", MODE="0660"
EOF
{
    echo "# OpenVRX Wi-Fi adapter source (host/wsdr): keep the kernel driver off the adapter."
    for m in "${MODS[@]}"; do echo "blacklist $m"; done
} > "$BLACKLIST"
command -v restorecon >/dev/null && restorecon "$RULES" "$BLACKLIST" || true
udevadm control --reload
for m in "${MODS[@]}"; do modprobe -r "$m" 2>/dev/null || true; done
udevadm trigger --subsystem-match=usb --action=change
echo "done: $RULES, $BLACKLIST; the rtw88 modules are unloaded."
echo "Replug the adapter (or it is already usable if it was plugged in)."
