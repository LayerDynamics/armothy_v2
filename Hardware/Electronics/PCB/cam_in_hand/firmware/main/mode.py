"""Convert a board-specific sensor configuration into immutable register lists."""
import hashlib
import json
import sys
from pathlib import Path


def number(v, lo=1, hi=65535):
    if type(v) is not int or not lo <= v <= hi:
        raise ValueError(f"Expected integer in [{lo}, {hi}], got {v!r}")
    return v


def oh3_readback(rows, right, width, height):
    """Direct writes in standby only. Masks follow preliminary OV9281 tables 2 and 7."""
    state = {}
    for reg, value, _ in rows:
        if reg == 0x0103 and value & 1:
            state.clear()
        if reg == 0x0100 and value:
            raise ValueError("Camera must remain in standby during setup")
        if reg == 0x3208:
            raise ValueError("Grouped writes need a separately validated state model")
        if reg == 0x3006 and right and value & 2:
            raise ValueError("U11 must never drive shared B5")
        if reg == 0x3027 and value & 2:
            raise ValueError("B5 register override forbidden")
        state[reg] = value
    checks = [(0x0100, 1, 0), (0x3006, 2, 0 if right else 2),
              (0x3027, 2, 0), (0x3823, 0x20, 0x20 if right else 0),
              (0x3808, 255, width >> 8), (0x3809, 255, width & 255),
              (0x380a, 255, height >> 8), (0x380b, 255, height & 255)]
    for reg, mask, required in checks:
        if reg not in state or state[reg] & mask != required:
            raise ValueError(f"OH3 {'U11' if right else 'U10'} missing or incorrect 0x{reg:04x}")
    return checks


def generate(raw, board="A4"):
    assemblies = {"OH3": "OV09281-H64A", "A4": "KLT-E4MPF-OV9281 V8.0"}
    if board not in assemblies:
        raise ValueError("Unknown camera board")
    if raw is None:
        return "const mode_t_cam mode = {0};\n"
    data = json.loads(raw)
    if data["module"] != assemblies[board] or data["xclk_hz"] != 24000000:
        raise ValueError("Wrong module or oscillator")
    if board == "OH3" and (data.get("board") != board or
                            data.get("sccb_7bit") != [0x60, 0x10] or
                            data.get("sync") != "U10_VSYNC_TO_U11_FSIN"):
        raise ValueError("OH3 requires strapped addresses and left-led hardware sync")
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
    if board == "OH3":
        for key in keys[2:]:
            rows = data[key]
            if len(rows) != 1 or rows[0][:2] != [0x0100, 1]:
                raise ValueError("Stream enable must be the only post-check write")
        for i, key in enumerate(keys[:2]):
            checks = oh3_readback(data[key], i == 1, w, h)
            out.append(f"static const check_t_cam checks{i}[] = {{")
            for reg, mask, expected in checks:
                out.append(f"{{{reg},{mask},{expected}}},")
            out.append("};")
    out.append("const mode_t_cam mode = {")
    out.append(f'{w},{h},{fps},{rate},{rail},{boot},"{hashlib.sha256(raw).hexdigest()}",{{')
    for key in keys:
        out.append("{%s,%d}," % (key, len(data[key])))
    timing = data.get("timing")
    out.append("},")
    if timing is not None:
        if board != "OH3" or timing["fixed_exposure"] is not True:
            raise ValueError("Requires fixed OH3 exposure")
        profile = dict(data)
        del profile["timing"]
        digest = hashlib.sha256(json.dumps(profile,sort_keys=True,separators=(",",":")).encode()).hexdigest()
        if timing["profile_sha256"] != digest:
            raise ValueError("Stale timing calibration")
        device, revision = [number(timing[k],1,0xffffffff) for k in ("device","revision")]
        period = 1000000 // fps
        out.append("{%d,%d,{" % (device,revision))
        windows = []
        completion = []
        for eye in ("left","right"):
            v = timing[eye]
            offset = number(v["midpoint_offset_us"],-period,period)
            duration = number(v["duration_us"],1,period)
            error = number(v["uncertainty_us"],1,100)
            low = number(v["min_eof_us"],1,period*3)
            high = number(v["max_eof_us"],low,period*3)
            if high-low >= period//2 or offset+(duration+1)//2+error > low:
                raise ValueError("Ambiguous trigger window")
            windows.append((offset,error))
            completion.append((low,high))
            out.append("{%d,%d,%d,%d,%d}," % (offset,duration,low,high,error))
        (a,x),(b,y) = windows
        if abs(a-b)+x+y > 100:
            raise ValueError("Unqualified exposure skew")
        # collect() has one pending slot per eye. A second frame from
        # the fast eye would replace its predecessor before pairing.
        if max(hi for _,hi in completion)-min(lo for lo,_ in completion) >= period:
            raise ValueError("Completion windows can overwrite an unpaired eye")
        out.append("}}")
    else:
        out.append("{0}")
    if board == "OH3":
        out.append(",{{checks0,sizeof(checks0)/sizeof(*checks0)},"
                   "{checks1,sizeof(checks1)/sizeof(*checks1)}}")
    out.append("};")
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    source, dest, *target = sys.argv[1:]
    Path(dest).write_text(generate(Path(source).read_bytes() if source else None, *target))
