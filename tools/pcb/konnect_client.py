#!/usr/bin/env python3
"""Bounded STDIO client for Armothy's local Konnect KiCad MCP server.

Adapted from /Users/ryanoboyle/mcu-lab/pcb_repair_mcp.py.
Uses .armothy-runtime/bin/konnect (copied from mcu-lab) with fallback to KiCad's
installed 3rdparty plugin binary.
"""
from __future__ import annotations

import json
from pathlib import Path
import selectors
import subprocess
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[2]
LOCAL_KONNECT = REPO_ROOT / ".armothy-runtime" / "bin" / "konnect"
FALLBACK_KONNECT = Path.home() / "Documents/KiCad/10.0/3rdparty/plugins/com_github_mixelpixx_konnect/bin/konnect"
KONNECT_CONFIG = Path.home() / "Library/Application Support/konnect/config.toml"
DEFAULT_BOARD = REPO_ROOT / "Hardware/Electronics/PCB/armothy_carrier/armothy_carrier.kicad_pcb"

konnect_bin = LOCAL_KONNECT if LOCAL_KONNECT.is_file() else FALLBACK_KONNECT
command = [str(konnect_bin), "--client", "codex"]
if KONNECT_CONFIG.is_file():
    command += ["--config", str(KONNECT_CONFIG)]

p = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
sel = selectors.DefaultSelector()
sel.register(p.stdout, selectors.EVENT_READ)
seq = 0


def rpc(method: str, params: dict):
    global seq
    seq += 1
    p.stdin.write(json.dumps({"jsonrpc": "2.0", "id": seq, "method": method, "params": params}) + "\n")
    p.stdin.flush()
    deadline = time.monotonic() + 90
    while time.monotonic() < deadline:
        if not sel.select(1):
            if p.poll() is not None:
                raise RuntimeError("Konnect exited unexpectedly")
            continue
        line = p.stdout.readline()
        if not line:
            continue
        response = json.loads(line)
        if response.get("id") == seq:
            if "error" in response:
                raise RuntimeError(response["error"])
            return response["result"]
    raise TimeoutError(method)


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: konnect_client.py list [tool_name ...] | <tool_name> '<json_args>'", file=sys.stderr)
        return 2
    try:
        rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "armothy-pcb", "version": "1"}})
        p.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n")
        p.stdin.flush()
        rpc(
            "tools/call",
            {
                "name": "load_toolset",
                "arguments": {
                    "name": [
                        "project", "pcb_board", "pcb_components", "pcb_routing", "verification",
                        "sch_export", "pcb_export", "sch_components", "sch_wiring",
                        "sch_analysis", "sch_batch", "sch_hierarchy", "library", "design_review",
                    ]
                },
            },
        )
        if sys.argv[1] == "list":
            names = set(sys.argv[2:])
            result = rpc("tools/list", {})
            print(json.dumps([t["name"] for t in result["tools"] if not names or t["name"] in names]))
        elif sys.argv[1] == "schema":
            names = set(sys.argv[2:])
            result = rpc("tools/list", {})
            print(json.dumps({t["name"]: t.get("inputSchema") for t in result["tools"] if not names or t["name"] in names}, indent=2))
        elif sys.argv[1] == "batch":
            calls = json.loads(Path(sys.argv[2]).read_text()) if len(sys.argv) > 2 and sys.argv[2] != "-" else json.loads(sys.stdin.read())
            outputs = []
            for idx, call in enumerate(calls):
                res = rpc("tools/call", {"name": call["tool"], "arguments": call.get("args", {})})
                texts = [item["text"] for item in res.get("content", []) if item.get("type") == "text"]
                outputs.append({"idx": idx, "tool": call["tool"], "isError": bool(res.get("isError")), "text": "\n".join(texts)})
                if res.get("isError"):
                    break
            print(json.dumps(outputs, indent=2))
        else:
            args = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
            if args.get("board") == "carrier":
                args["board"] = str(DEFAULT_BOARD)
            result = rpc("tools/call", {"name": sys.argv[1], "arguments": args})
            for item in result.get("content", []):
                if item.get("type") == "text":
                    print(item["text"])
        return 0
    finally:
        p.terminate()
        try:
            p.wait(timeout=3)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()


if __name__ == "__main__":
    sys.exit(main())
