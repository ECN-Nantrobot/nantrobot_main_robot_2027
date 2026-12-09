#!/usr/bin/env bash
set -eu

boot="${BOOT_DIR:-/boot/firmware}"
model_file="${MODEL_FILE:-/proc/device-tree/model}"
kernel_cmdline="${KERNEL_CMDLINE:-/proc/cmdline}"
uart="${UART:-/dev/ttyAMA0}"
service="${SYSTEMD_DIR:-/etc/systemd/system}/nantrobot.service"
workspace="${WORKSPACE:-$(cd "$(dirname "$0")/../../../.." && pwd)}"
systemctl_cmd="${SYSTEMCTL:-systemctl}"
usermod_cmd="${USERMOD:-usermod}"
config="$boot/config.txt"
cmdline="$boot/cmdline.txt"
console='(^| )console=(serial0|ttyAMA0),[0-9]+'

# UART0 exists, the kernel booted without a console on it, and the service is installed.
set_up() {
  [ -e "$uart" ] && ! grep -qE "$console" "$kernel_cmdline" && [ -e "$service" ]
}

case "$(tr -d '\0' 2>/dev/null < "$model_file")" in
  *"Raspberry Pi 5"*) ;;
  *)
    [ "${1:-}" = --check ] && exit 0
    echo "Not a Raspberry Pi 5; nothing to do." >&2
    exit 1
    ;;
esac

if [ "${1:-}" = --check ]; then
  set_up && exit 0
  echo "The Pi needs setting up."
  exit 1
fi

backup() {
  [ -e "$1.nantrobot.bak" ] || cp -p "$1" "$1.nantrobot.bak"
}

changed=0
if ! grep -qxF dtparam=uart0=on "$config"; then
  backup "$config"
  printf '\n[all]\n# Added by nantrobot setup_pi.sh\ndtparam=uart0=on\n' >> "$config"
  echo "config.txt: added dtparam=uart0=on"
  changed=1
fi
if grep -qE "$console" "$cmdline"; then
  backup "$cmdline"
  sed -E -i.tmp "s/$console//g; s/^ +//" "$cmdline"
  rm -f "$cmdline.tmp"
  echo "cmdline.txt: removed the serial console"
  changed=1
fi

user=$(stat -c %U "$workspace")
[ "$user" = root ] || "$usermod_cmd" -aG dialout "$user"

if [ ! -e "$service" ]; then
  home=$(getent passwd "$user" | cut -d: -f6)
  sed -e "s|^User=.*|User=$user|" \
      -e "s|^Environment=WORKSPACE=.*|Environment=WORKSPACE=$workspace|" \
      -e "s|^Environment=BAG_DIR=.*|Environment=BAG_DIR=$home/bags|" \
      "$workspace/install/nantrobot_bringup/share/nantrobot_bringup/systemd/nantrobot.service" > "$service"
  "$systemctl_cmd" daemon-reload
  "$systemctl_cmd" enable nantrobot.service
  echo "Installed and enabled $service for $user in $workspace"
fi

if set_up; then
  echo "Pi set up."
elif [ "$changed" = 1 ]; then
  echo "Rebooting to apply the boot changes"
  "$systemctl_cmd" reboot
else
  echo "The boot files are set up, but the Pi booted without them taking effect: $uart is missing" \
       "or the kernel has a console on it. Check $config and $cmdline." >&2
  exit 1
fi
