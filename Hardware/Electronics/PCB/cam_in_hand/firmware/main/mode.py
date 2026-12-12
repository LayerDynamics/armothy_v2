"""Convert an externally verified KLT configuration into immutable register lists."""
import hashlib
import json
import sys
from pathlib import Path


def number(v, lo=1, hi=65535):
    if type(v) is not int or not lo <= v <= hi:
        raise ValueError(f"Expected integer in [{lo}, {hi}], got {v!r}")
    return v


def generate(raw):
    if raw is None:
        return "const mode_t_cam mode = {0};\n"
    data = json.loads(raw)
    if data["module"] != "KLT-E4MPF-OV9281 V8.0" or data["xclk_hz"] != 24000000:
        raise ValueError("Wrong module or oscillator")
    w, h, fps = [number(data[k]) for k in ("width", "height", "fps")]
    if (w, h, fps) not in ((640, 480, 60), (1280, 800, 15)):
        raise ValueError("Unknown acquisition profile")
    rate = number(data["lane_mbps"], 1, 1500)
    if 2 * rate * 1000000 < w * h * fps * 8:
        raise ValueError("CSI rate below raw payload")
    rail = number(data["rail_ms"])
    boot = number(data["reset_release_ms"])
    out = []
    keys = ("left_dvp8_vsync", "right_csi2_raw8_fsin", "arm_right", "start_left")
    for key in keys:
        rows = data[key]
        number(len(rows), 1, 2048)
        out.append(f"static const write_t_cam {key}[] = {{")
        for address, value, wait in rows:
            out.append("{%d,%d,%d}," % (number(address, 0), number(value, 0, 255), number(wait, 0)))
        out.append("};")
    out.append("const mode_t_cam mode = {")
    out.append(f'{w},{h},{fps},{rate},{rail},{boot},"{hashlib.sha256(raw).hexdigest()}",{{')
    for key in keys:
        out.append("{%s,%d}," % (key, len(data[key])))
    out.append("}};")
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    source, dest = sys.argv[1:]
    Path(dest).write_text(generate(Path(source).read_bytes() if source else None))
