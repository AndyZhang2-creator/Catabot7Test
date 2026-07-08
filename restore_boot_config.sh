#!/usr/bin/env bash
set -euo pipefail

if [[ "${EUID:-$(id -u)}" -ne 0 ]]; then
  echo "Run with sudo: sudo bash /home/catabot-7/restore_boot_config.sh" >&2
  exit 1
fi

src="/home/catabot-7/config.txt.recovered"
dst="/boot/firmware/config.txt"
backup="/boot/firmware/config.txt.bad-$(date +%Y%m%d-%H%M%S)"

if [[ ! -f "$src" ]]; then
  echo "Missing recovered config: $src" >&2
  exit 1
fi

cp "$dst" "$backup"
cp "$src" "$dst"
sync "$dst" 2>/dev/null || sync

echo "Saved broken config as: $backup"
echo "Restored: $dst"
grep -nE 'dtoverlay=imx219|enable_uart|dtoverlay=uart0|gpio=18' "$dst"
