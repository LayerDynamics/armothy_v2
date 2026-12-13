#!/usr/bin/env bash
# Canonical local-to-Raspberry-Pi-5 rsync deployment for Armothy 6-DOF.
# Adapted from WSS-POC-1/scripts/deploy-pi.sh (root-owned rsync, checksum
# dry-run -> apply -> post-apply convergence verification, zero remote edits).
set -euo pipefail

usage() {
    echo "Usage: $0 --check-local|--check|--apply [--setup]" >&2
    echo "  Env overrides: ARMOTHY_PI_HOST (default: ubuntu@armothy.local)" >&2
    echo "                 ARMOTHY_PI_HOST_KEY_ALIAS (optional existing known_hosts identity)" >&2
    echo "                 ARMOTHY_PI_ROOT (default: /opt/armothy/)" >&2
    exit 2
}

if [[ $# -lt 1 || $# -gt 2 || ( "$1" != "--check-local" && "$1" != "--check" && "$1" != "--apply" ) ]]; then
    usage
fi

mode=$1
run_setup=0
if [[ $# -eq 2 ]]; then
    if [[ "$2" == "--setup" ]]; then
        run_setup=1
    else
        usage
    fi
fi

project_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
pi_host=${ARMOTHY_PI_HOST:-ubuntu@armothy.local}
remote_root=${ARMOTHY_PI_ROOT:-/opt/armothy/}

if [[ ! "$pi_host" =~ ^[a-zA-Z0-9._-]+@[a-zA-Z0-9._-]+$ ]]; then
    echo "ERROR: Invalid ARMOTHY_PI_HOST='$pi_host' (expected user@host, e.g. ubuntu@armothy.local)" >&2
    exit 2
fi

# This path is embedded in remote commands and is the rsync deletion boundary.
# Reject root and dot segments as well as shell metacharacters.
if [[ ! "$remote_root" =~ ^/[a-zA-Z0-9._/-]+$ || "$remote_root" == "/" ||
      "$remote_root" =~ (^|/)\.\.?(/|$) || "$remote_root" == *"//"* ]]; then
    echo "ERROR: Invalid ARMOTHY_PI_ROOT (expected a non-root absolute path without dot segments)" >&2
    exit 2
fi
remote_root="${remote_root%/}/"

python3 "$project_root/tools/check_deploy_inputs.py" --root "$project_root"
if [[ "$mode" == "--check-local" ]]; then
    exit 0
fi

ssh_options=(-o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=15 -o ServerAliveCountMax=2)
rsync_ssh="ssh -o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=15 -o ServerAliveCountMax=2"
if [[ -n "${ARMOTHY_PI_HOST_KEY_ALIAS:-}" ]]; then
    if [[ ! "$ARMOTHY_PI_HOST_KEY_ALIAS" =~ ^[a-zA-Z0-9._-]+$ ]]; then
        echo "ERROR: Invalid ARMOTHY_PI_HOST_KEY_ALIAS" >&2
        exit 2
    fi
    ssh_options+=(-o "HostKeyAlias=$ARMOTHY_PI_HOST_KEY_ALIAS" -o StrictHostKeyChecking=yes)
    rsync_ssh+=" -o HostKeyAlias=$ARMOTHY_PI_HOST_KEY_ALIAS -o StrictHostKeyChecking=yes"
fi
rsync_flags=(
    -a --delete --no-times --checksum --itemize-changes --omit-dir-times --timeout=30 --chown=root:root
    -e "$rsync_ssh" --rsync-path="sudo -n rsync"
)

excludes=(
    --exclude=.git/
    --exclude=.gitignore
    --exclude=.gitmodules
    --exclude=.DS_Store
    --exclude=.venv/
    --exclude=.armothy-runtime/
    --exclude=.agents/
    --exclude=.codex/
    --exclude=.gemini/
    --exclude=.github/
    --exclude=.pytest_cache/
    --exclude=__pycache__/
    --exclude='*.pyc'
    --exclude='*Critical.md'
    --exclude='*Todo.md'
    --exclude=CAD/
    --exclude=Docs/
    --exclude=Print/
    --exclude=Reference/
    --exclude=plugins/
    --exclude=/tools/
    --exclude=/Hardware/
    --exclude=/Todo.md
    --exclude=Control/sim/libarmothy_fw.dylib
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

if [[ "$mode" == "--apply" ]]; then
    echo "Apply will delete obsolete files inside $remote_root; excluded runtime data stays protected."
fi

echo "Preflight: verifying SSH + passwordless sudo rsync on $pi_host..."
ssh "${ssh_options[@]}" "$pi_host" "sudo -n rsync --version >/dev/null"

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
# Client expansion is intentional; remote_root passed strict path validation above.
# shellcheck disable=SC2029
ssh "${ssh_options[@]}" "$pi_host" "sudo -n mkdir -p '$remote_root'"
rsync_deploy 0

echo "=== Post-apply convergence check ==="
post_out=$(rsync_deploy 1)
if [[ -n "$post_out" ]]; then
    echo "ERROR: Post-apply dry run still shows differences:" >&2
    echo "$post_out" >&2
    exit 1
fi
echo "Deploy converged cleanly at $pi_host:$remote_root"

if [[ "$run_setup" == "1" ]]; then
    echo "=== Running remote Pi 5 bootstrap (tools/setup-pi5.sh) ==="
    # Client expansion uses the validated root and user@host fields.
    # shellcheck disable=SC2029
    ssh "${ssh_options[@]}" "$pi_host" \
        "sudo -n env ARMOTHY_ROOT='${remote_root%/}' ARMOTHY_PI_USER='${pi_host%@*}' bash -s" \
        < "$project_root/tools/setup-pi5.sh"
else
    echo "=== Updating Pi dependencies and restarting armothy-portal.service ==="
    # Client expansion is intentional for the validated positional root argument.
    # shellcheck disable=SC2029
    ssh "${ssh_options[@]}" "$pi_host" "sudo -n bash -s -- '${remote_root%/}'" <<'REMOTE'
set -euo pipefail
root=$1
python="$root/.venv/bin/python"
if [[ ! -x "$python" ]]; then
    echo "ERROR: Pi runtime missing; deploy with --apply --setup first" >&2
    exit 1
fi
"$python" -m pip install --no-cache-dir -r "$root/Control/web-portal/backend/requirements.txt" \
    -r "$root/Control/web-portal/backend/requirements-pi5.txt"
"$python" -m pip check
systemctl restart armothy-portal.service
systemctl is-active --quiet armothy-portal.service
"$python" - <<'PYREADY'
import json
import time
from urllib.request import urlopen
until = time.monotonic() + 30
while time.monotonic() < until:
    try:
        with urlopen("http://127.0.0.1:8080/api/health", timeout=1) as response:
            status = json.load(response).get("status")
        if status in ("ok", "degraded"):
            print("Armothy API ready:", status)
            break
    except (OSError, ValueError):
        pass
    time.sleep(1)
else:
    raise SystemExit("Armothy API failed readiness after deployment")
PYREADY
REMOTE
fi
