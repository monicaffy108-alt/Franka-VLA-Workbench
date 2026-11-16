#!/usr/bin/env bash
# Install the station-specific rule; never open the serial port or move hardware.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
SOURCE="$ROOT/pi05_control/udev/99-rpent-robotiq-latency.rules"
RULE=/etc/udev/rules.d/99-rpent-robotiq-latency.rules
DEVICE=/dev/serial/by-id/usb-FTDI_USB_TO_RS-485_DAASNELD-if00-port0
if [[ ${EUID} -ne 0 ]]; then
  printf 'Root permission required. Run: sudo bash %q\n' "${BASH_SOURCE[0]}" >&2
  exit 1
fi
# Validate identity before modifying system configuration.
TTY="$(basename -- "$(readlink -f -- "$DEVICE")")"
[[ -c "$DEVICE" && "$TTY" =~ ^ttyUSB[0-9]+$ ]] || { echo 'Expected FTDI device is absent' >&2; exit 1; }
INFO="$(udevadm info --query=property --name="$DEVICE")"
for property in ID_VENDOR_ID=0403 ID_MODEL_ID=6015 ID_SERIAL_SHORT=DAASNELD; do
  grep -Fxq "$property" <<< "$INFO" || { echo "Unexpected USB identity: $property" >&2; exit 1; }
done
PARAMETER="/sys/class/tty/$TTY/device/latency_timer"
[[ -f "$PARAMETER" ]] || { echo 'FTDI latency_timer not found' >&2; exit 1; }
udevadm verify "$SOURCE"
if [[ -e "$RULE" ]] && ! cmp -s "$SOURCE" "$RULE"; then
  BACKUP="$(mktemp "${RULE}.backup.XXXXXX")"
  cp -p -- "$RULE" "$BACKUP"
  printf 'Existing rule backed up to %s\n' "$BACKUP"
fi
install -o root -g root -m 0644 -- "$SOURCE" "$RULE"
udevadm control --reload-rules
# Target the usb-serial port event only, not all USB devices or the robot.
udevadm trigger --action=change "/sys/class/tty/$TTY/device"
udevadm settle --timeout=5
# Apply now too, and verify rather than assuming the rule succeeded.
printf '1\n' > "$PARAMETER"
[[ "$(cat "$PARAMETER")" == 1 ]] || { echo 'Latency readback failed' >&2; exit 1; }
printf 'FTDI latency_timer=1 ms for %s\nPersistent rule: %s\n' "$DEVICE" "$RULE"
printf 'No gripper activation, serial command, robot connection, or USB rebind was issued.\n'
