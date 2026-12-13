#!/usr/bin/env python3
"""Fail deployment before SSH when the frontend build is missing or stale."""
import argparse
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]


def check(root: Path) -> None:
    frontend = root / 'Control/web-portal/frontend'
    dist = frontend / 'dist'
    index = dist / 'index.html'
    if not index.is_file():
        raise RuntimeError('Missing frontend dist/index.html; run npm run build in Control/web-portal/frontend')
    sources = list((frontend / 'src').rglob('*'))
    for pattern in ('package*.json', '*config*', 'index.html'):
        sources.extend(frontend.glob(pattern))
    if (frontend / 'public').exists():
        sources.extend((frontend / 'public').rglob('*'))
    sources = [p for p in sources if p.is_file() and not p.name.endswith('.tsbuildinfo')]
    if not sources:
        raise RuntimeError('Frontend source inputs missing')
    outputs = [index]
    for asset in re.findall(r'(?:src|href)=["\']([^"\']+)["\']', index.read_text()):
        if asset.startswith(('http:', 'https:', 'data:', '#')):
            continue
        target = (dist / asset.lstrip('/').split('?', 1)[0]).resolve()
        if not target.is_relative_to(dist.resolve()) or not target.is_file():
            raise RuntimeError(f'Missing or invalid built frontend asset: {asset}')
        outputs.append(target)
    latest = max(sources, key=lambda p: p.stat().st_mtime_ns)
    if any(p.stat().st_mtime_ns < latest.stat().st_mtime_ns for p in outputs):
        raise RuntimeError(f'Frontend build is older than {latest.relative_to(root)}; run npm run build')
    for name in ('requirements.txt', 'requirements-pi5.txt'):
        path = root / 'Control/web-portal/backend' / name
        if not path.is_file() or not path.read_text().strip():
            raise RuntimeError(f'Missing or empty Pi dependency file: {name}')
    print('LOCAL DEPLOY INPUTS PASSED: frontend build and Pi dependency files')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=ROOT)
    args = parser.parse_args()
    try:
        check(args.root.resolve())
    except RuntimeError as exc:
        raise SystemExit(str(exc))
