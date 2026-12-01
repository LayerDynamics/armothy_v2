#!/usr/bin/env python3
"""Read-only Fusion 360 MCP job & CAD/Print activity inspector for Armothy."""
from __future__ import annotations

import argparse
import datetime
import json
from pathlib import Path
import sqlite3
import sys

REPO_ROOT = Path(__file__).resolve().parents[1]
JOBS_DB = REPO_ROOT / ".armothy-runtime" / "fusion-mcp" / "jobs.sqlite3"


def read_recent_jobs(limit: int = 15) -> list[dict]:
    if not JOBS_DB.exists():
        return []
    con = sqlite3.connect(f"file:{JOBS_DB}?mode=ro", uri=True)
    rows: list[tuple[float, dict]] = []
    try:
        for jid, raw in con.execute("SELECT id, data FROM jobs"):
            try:
                d = json.loads(raw)
            except Exception:
                continue
            ts = float(d.get("updated_at") or d.get("created_at") or 0.0)
            res = d.get("result")
            err = d.get("error") or (res.get("error") if isinstance(res, dict) else "") or ""
            rows.append((
                ts,
                {
                    "id": jid,
                    "timestamp": ts,
                    "time": datetime.datetime.fromtimestamp(ts).strftime("%Y-%m-%d %H:%M:%S") if ts else "",
                    "status": str(d.get("status") or ""),
                    "tool": str(d.get("tool") or ""),
                    "error": str(err),
                },
            ))
    finally:
        con.close()
    rows.sort(key=lambda r: r[0], reverse=True)
    return [r[1] for r in rows[:limit]]


def read_recent_files(limit: int = 10) -> list[dict]:
    found: list[tuple[float, str]] = []
    for sub in ("CAD", "Print"):
        base = REPO_ROOT / sub
        if not base.exists():
            continue
        for p in base.rglob("*"):
            if p.is_file() and "__pycache__" not in p.parts and not p.name.startswith("."):
                st = p.stat()
                found.append((st.st_mtime, str(p.relative_to(REPO_ROOT))))
    found.sort(reverse=True)
    return [
        {
            "path": rel,
            "modified": datetime.datetime.fromtimestamp(mt).strftime("%Y-%m-%d %H:%M:%S"),
        }
        for mt, rel in found[:limit]
    ]


def main() -> int:
    ap = argparse.ArgumentParser(description="Inspect Armothy Fusion 360 MCP jobs and CAD activity")
    ap.add_argument("--limit", type=int, default=12)
    ap.add_argument("--json", action="store_true", dest="as_json")
    args = ap.parse_args()

    jobs = read_recent_jobs(limit=args.limit)
    files = read_recent_files(limit=10)
    running = [j for j in jobs if j["status"] in ("running", "queued")]
    failed = [j for j in jobs if "fail" in j["status"] or "error" in j["status"] or j["error"]]

    payload = {
        "jobs_db_present": JOBS_DB.exists(),
        "running_count": len(running),
        "recent_jobs": jobs,
        "recent_files": files,
        "recent_failures": failed[:5],
    }

    if args.as_json:
        print(json.dumps(payload, indent=2))
        return 0

    print(f"Fusion MCP jobs DB: {'present' if JOBS_DB.exists() else 'missing'} | Running: {len(running)}")
    print("\nRecent Fusion Jobs:")
    for j in jobs:
        err_note = f" | {j['error'][:90]}" if j["error"] else ""
        print(f"  {j['time'][11:]} | {j['status']:27s} | {j['tool']:22s} | {j['id']}{err_note}")
    print("\nRecently Modified CAD / Print Files:")
    for f in files:
        print(f"  {f['modified']} | {f['path']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
