"""Check the active Pi device tree after firmware has applied boot overlays."""
from pathlib import Path
import sys


def prop(node, name):
    return (node / name).read_bytes().rstrip(b"\0")


def enabled(node, root):
    while node != root:
        if (node / "status").exists() and prop(node, "status") not in (b"ok", b"okay"):
            return False
        node = node.parent
    return True


def check(root, i2c_device):
    if not i2c_device.is_char_device():
        raise ValueError("Missing /dev/i2c-1. Enable dtparam=i2c_arm=on and reboot.")
    for alias, expected in (("i2c1", True), ("spi0", False)):
        node = root / prop(root / "aliases", alias).decode().lstrip("/")
        if not node.is_dir() or enabled(node, root) != expected:
            raise ValueError(f"Unexpected {alias} configuration. Set dtparam=i2c_arm=on and dtparam=spi=off and reboot.")
    for compatible in root.rglob("compatible"):
        node = compatible.parent
        if b"w1-gpio" in prop(node, "compatible").split(b"\0") and enabled(node, root):
            # w1-gpio's first GPIO specifier is its data line (phandle, BCM offset, flags).
            gpios = (node / "gpios").read_bytes()
            if len(gpios) < 12 or int.from_bytes(gpios[4:8], "big") == 4:
                raise ValueError("Disable the w1-gpio overlay on BCM 4 and reboot.")


if __name__ == "__main__":
    try:
        check(Path("/proc/device-tree"), Path("/dev/i2c-1"))
    except (ValueError, OSError) as exc:
        sys.exit(f"Pi 5 boot preflight failed: {exc}")
    print("Pi 5 boot preflight passed: I2C-1 enabled, SPI0 disabled, BCM 4 free of w1-gpio.")
