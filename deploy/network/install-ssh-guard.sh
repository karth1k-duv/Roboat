#!/usr/bin/env bash
# Key-only SSH, reachable only from the hotspot (end0), Tailscale and loopback.
# Run on the Jetson with sudo from a release directory. A 3-minute dead-man timer
# undoes everything unless you confirm from a NEW SSH session with:
#   sudo systemctl stop roboat-ssh-guard-rollback.timer
set -euo pipefail
(( EUID == 0 )) || { echo 'Run with sudo.' >&2; exit 1; }
deploy=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
user=${SUDO_USER:?Run through sudo from the operator account.}
keys=$(getent passwd "$user" | cut -d: -f6)/.ssh/authorized_keys
grep -qE '^(ssh-|ecdsa-)' "$keys" || { echo "No SSH keys in $keys; refusing to disable passwords." >&2; exit 1; }
backup=/etc/roboat/ssh-guard-$(date -u +%Y%m%dT%H%M%SZ)
install -d -m 0700 "$backup"
cp -a /etc/ssh/sshd_config.d "$backup/"
systemctl list-unit-files saned.socket --no-legend >"$backup/saned.txt" 2>/dev/null || true
install -m 0644 "$deploy/ssh/10-roboat.conf" /etc/ssh/sshd_config.d/10-roboat.conf
sshd -t
install -m 0644 "$deploy/systemd/roboat-ssh-guard.service" /etc/systemd/system/roboat-ssh-guard.service
systemctl daemon-reload
systemd-run --unit roboat-ssh-guard-rollback --on-active=180 /bin/sh -c \
  "rm -f /etc/ssh/sshd_config.d/10-roboat.conf; systemctl disable --now roboat-ssh-guard.service; systemctl restart ssh.service"
systemctl enable --now roboat-ssh-guard.service
systemctl restart ssh.service
systemctl disable --now saned.socket 2>/dev/null || true
echo "Applied. Backup: $backup"
echo "Open a NEW SSH session now; if it works, run: sudo systemctl stop roboat-ssh-guard-rollback.timer"
