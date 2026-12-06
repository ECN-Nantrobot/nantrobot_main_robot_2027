#!/usr/bin/env bash
# One-time setup of the Pi's GPIO UART for the MCU link. Run with sudo, then reboot.
# Tests override BOOT_DIR, MODEL_FILE, SYSTEMCTL and USERMOD.
set -eu

boot="${BOOT_DIR:-/boot/firmware}"
model_file="${MODEL_FILE:-/proc/device-tree/model}"
systemctl_cmd="${SYSTEMCTL:-systemctl}"
usermod_cmd="${USERMOD:-usermod}"
config="$boot/config.txt"
cmdline="$boot/cmdline.txt"
changed=0

for file in "$config" "$cmdline"; do
  if [ ! -w "$file" ]; then
    echo "Cannot write $file. Run with sudo on the Pi." >&2
    exit 1
  fi
done

model=$(tr -d '\0' < "$model_file" 2>/dev/null || echo unknown)
echo "Model: $model"

backup() {
  [ -e "$1.nantrobot.bak" ] || cp -p "$1" "$1.nantrobot.bak"
}

config_line() {
  if grep -qxF "$1" "$config"; then
    return
  fi
  backup "$config"
  if ! grep -qxF "# Added by nantrobot setup_pi.sh" "$config"; then
    printf '\n[all]\n# Added by nantrobot setup_pi.sh\n' >> "$config"
  fi
  echo "$1" >> "$config"
  echo "config.txt: added $1"
  changed=1
}

case "$model" in
  *"Raspberry Pi 5"*)
    config_line "dtparam=uart0=on"
    port=/dev/ttyAMA0
    ;;
  *"Raspberry Pi"*)
    config_line "enable_uart=1"
    config_line "dtoverlay=disable-bt"
    "$systemctl_cmd" disable --now hciuart.service >/dev/null 2>&1 || true
    port=/dev/serial0
    ;;
  *)
    echo "Not a Raspberry Pi; nothing to do." >&2
    exit 1
    ;;
esac

if grep -qE '(^| )console=(serial0|ttyAMA0|ttyS0),[0-9]+' "$cmdline"; then
  backup "$cmdline"
  sed -E -i.tmp 's/(^| )console=(serial0|ttyAMA0|ttyS0),[0-9]+//g; s/^ +//' "$cmdline"
  rm -f "$cmdline.tmp"
  echo "cmdline.txt: removed the serial console"
  changed=1
fi

for unit in serial-getty@serial0.service serial-getty@ttyAMA0.service serial-getty@ttyS0.service; do
  "$systemctl_cmd" disable --now "$unit" >/dev/null 2>&1 || true
done

user="${SUDO_USER:-}"
if [ -n "$user" ] && [ "$user" != root ]; then
  "$usermod_cmd" -aG dialout "$user"
  echo "Added $user to dialout (takes effect at the next login)"
fi

echo "Set serial_port: $port in nantrobot_hardware/config/hardware.yaml"
if [ "$changed" = 1 ]; then
  echo "Reboot to apply: sudo reboot"
else
  echo "Boot configuration already set up."
fi
