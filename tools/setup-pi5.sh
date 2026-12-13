#!/usr/bin/env bash
# Idempotent Raspberry Pi 5 (Ubuntu 24.04 / Debian) bootstrap & provisioning script for Armothy 6-DOF.
# Run on the Pi 5 (or via `tools/deploy-pi.sh --apply --setup`):
#   tools/deploy-pi.sh --apply --setup (streams this workstation script over SSH)
set -euo pipefail

ARMOTHY_ROOT="${ARMOTHY_ROOT:-/opt/armothy}"
ARMOTHY_USER="${ARMOTHY_PI_USER:-${SUDO_USER:-ubuntu}}"
VENV_DIR="${ARMOTHY_ROOT}/.venv"
BACKEND_DIR="${ARMOTHY_ROOT}/Control/web-portal/backend"
FRONTEND_DIST="${ARMOTHY_ROOT}/Control/web-portal/frontend/dist/index.html"
UDEV_SRC="${ARMOTHY_ROOT}/Control/web-portal/deploy/99-armothy-pi5.rules"
SERVICE_SRC="${ARMOTHY_ROOT}/Control/web-portal/deploy/armothy-portal.service"

echo "=== Armothy Pi 5 Preflight & Provisioning ==="
echo "  Root : ${ARMOTHY_ROOT}"
echo "  User : ${ARMOTHY_USER}"

# 1. Verify I2C-1 and check for conflicting boot overlays (SPI on BCM 7/8, 1-Wire on BCM 4)
deploy_dir="${ARMOTHY_ROOT}/Control/web-portal/deploy"
python3 "${deploy_dir}/check-pi5-boot.py"

# 2. Verify frontend bundle exists
if [[ ! -f "$FRONTEND_DIST" ]]; then
    echo "ERROR: Built frontend not found at ${FRONTEND_DIST}. Build locally with 'cd Control/web-portal/frontend && npm run build' before deploying." >&2
    exit 1
fi

# 3. Create/update Pi 5 Python virtualenv and install backend + Pi 5 hardware deps
if [[ ! -x "${VENV_DIR}/bin/python" ]]; then
    python3 -m venv --symlinks "${VENV_DIR}"
fi
"${VENV_DIR}/bin/python" -m pip install --no-cache-dir --upgrade pip
"${VENV_DIR}/bin/python" -m pip install --no-cache-dir \
    -r "${BACKEND_DIR}/requirements.txt" \
    -r "${BACKEND_DIR}/requirements-pi5.txt"

"${VENV_DIR}/bin/python" -m pip check

# Ubuntu may not ship an i2c group; the service and udev rules require it.
if ! getent group i2c >/dev/null 2>&1; then
    groupadd --system i2c
fi

# 4. Install udev rules for /dev/armothy_esp32 and /dev/gpiochip*
install -d /etc/armothy /usr/local/libexec/armothy
install -m 0644 "${deploy_dir}/match-esp32" "${deploy_dir}/check-pi5-boot.py" /usr/local/libexec/armothy/
install -m 0644 "${UDEV_SRC}" /etc/udev/rules.d/99-armothy-pi5.rules
udevadm control --reload-rules
udevadm trigger || true

# 5. Ensure service user is in dialout, i2c, video groups (never nonexistent 'gpio')
if id -u "${ARMOTHY_USER}" >/dev/null 2>&1; then
    for grp in dialout i2c video; do
        if getent group "$grp" >/dev/null 2>&1; then
            usermod -aG "$grp" "${ARMOTHY_USER}" || true
        fi
    done
fi

# 6. Install parameterized systemd unit (with StateDirectory=armothy -> /var/lib/armothy)
sed -e "s|^User=.*|User=${ARMOTHY_USER}|" -e "s|/opt/armothy/|${ARMOTHY_ROOT}/|g" "${SERVICE_SRC}" > /etc/systemd/system/armothy-portal.service
chmod 0644 /etc/systemd/system/armothy-portal.service
systemctl daemon-reload
systemctl enable armothy-portal.service
systemctl restart armothy-portal.service
# A running process immediately after ExecStart is not proof of successful startup.
if ! "${VENV_DIR}/bin/python" - <<'PYREADY'
import json
import time
from urllib.request import urlopen

deadline = time.monotonic() + 30
last_error = "not started"
while time.monotonic() < deadline:
    try:
        with urlopen("http://127.0.0.1:8080/api/health", timeout=1) as response:
            health = json.load(response)
        if health.get("status") in ("ok", "degraded"):
            print("Armothy API ready:", health["status"])
            break
        last_error = "unexpected health response"
    except Exception as exc:
        last_error = str(exc)
    time.sleep(1)
else:
    raise SystemExit("Armothy API failed to start: " + last_error)
PYREADY
then
    journalctl -u armothy-portal.service --no-pager -n 60
    exit 1
fi
systemctl --no-pager --full status armothy-portal.service
systemctl is-active --quiet armothy-portal.service

echo "=== Armothy Pi 5 provisioning complete ==="
