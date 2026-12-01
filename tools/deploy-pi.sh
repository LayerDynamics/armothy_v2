#!/usr/bin/env bash
# Canonical local-to-Raspberry-Pi-5 rsync deployment for Armothy 6-DOF.
# Adapted from WSS-POC-1/scripts/deploy-pi.sh (root-owned rsync, checksum
# dry-run -> apply -> post-apply convergence verification, zero remote edits).
set -euo pipefail

usage() {
    echo "Usage: $0 --check|--apply" >&2
    echo "  Env overrides: ARMOTHY_PI_HOST (default: ubuntu@192.168.1.120)" >&2
    echo "                 ARMOTHY_PI_ROOT (default: /opt/armothy/)" >&2
    exit 2
}

if [[ $# -ne 1 || ( "$1" != "--check" && "$1" != "--apply" ) ]]; then
    usage
fi

mode=$1
project_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
pi_host=${ARMOTHY_PI_HOST:-ubuntu@192.168.1.120}
remote_root=${ARMOTHY_PI_ROOT:-/opt/armothy/}

ssh_options=(-o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=15 -o ServerAliveCountMax=2)
rsync_ssh="ssh -o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=15 -o ServerAliveCountMax=2"
rsync_flags=(
    -a --no-times --checksum --itemize-changes --omit-dir-times --timeout=30 --chown=root:root
    -e "$rsync_ssh" --rsync-path="sudo -n rsync"
)

excludes=(
    --exclude=.git/
    --exclude=.gitignore
    --exclude=.gitmodules
    --exclude=.DS_Store
    --exclude=.armothy-runtime/
    --exclude=.agents/
    --exclude=.codex/
    --exclude=.gemini/
    --exclude=.github/
    --exclude=__pycache__/
    --exclude='*.pyc'
    --exclude=CAD/
    --exclude=Docs/
    --exclude=Print/
    --exclude=Reference/
    --exclude=plugins/
    --exclude=tools/pcb/
    --exclude=Control/esp32/.pio/
    --exclude=Control/web-portal/frontend/node_modules/
    --exclude=Control/web-portal/backend/data/
    --exclude=datasets/
    --exclude=outputs/
)

rsync_deploy() {
    local dry_run=$1
    local args=("${rsync_flags[@]}" "${excludes[@]}")
    if [[ "$dry_run" == "1" ]]; then
        args+=(--dry-run)
    fi
    rsync "${args[@]}" "$project_root/" "$pi_host:$remote_root"
}

echo "Preflight: verifying SSH + passwordless sudo rsync on $pi_host..."
ssh "${ssh_options[@]}" "$pi_host" "sudo -n mkdir -p '$remote_root' && sudo -n rsync --version >/dev/null"

echo "=== Dry-run checksum diff ($project_root -> $pi_host:$remote_root) ==="
diff_out=$(rsync_deploy 1)
if [[ -n "$diff_out" ]]; then
    echo "$diff_out"
else
    echo "(no differences)"
fi

if [[ "$mode" == "--check" ]]; then
    exit 0
fi

echo "=== Applying rsync to $pi_host:$remote_root ==="
rsync_deploy 0

echo "=== Post-apply convergence check ==="
post_out=$(rsync_deploy 1)
if [[ -n "$post_out" ]]; then
    echo "ERROR: Post-apply dry run still shows differences:" >&2
    echo "$post_out" >&2
    exit 1
fi
echo "Deploy converged cleanly at $pi_host:$remote_root"
