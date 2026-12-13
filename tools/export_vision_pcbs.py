"""Export current KiCad boards and publish source-bound STEP receipts.

Fresh KiCad output is staged outside the checkout. An existing STEP is retained
only when its complete DATA section matches the fresh export byte for byte.
This preserves existing CAD source hashes when only header timestamps change.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'Control/sim'))
from pcb_provenance import sha256, step_data, receipt_path, verify_export

BOARDS = {
    'H4': ('hand_H4', 'Armothy_Hand_H4', 'Armothy_Hand_H4_assembly'),
    'OH4': ('overhead_OH4', 'Armothy_Overhead', 'Armothy_Overhead_OH4_assembly'),
}


def export_one(name, cli, staging):
    folder, stem, output = BOARDS[name]
    folder = ROOT / 'Hardware/Electronics/PCB/cam_in_hand' / folder
    board, step = folder / (stem + '.kicad_pcb'), folder / (output + '.step')
    source_hash = sha256(board)
    staged = staging / step.name
    command = [cli, 'pcb', 'export', 'step', '--subst-models', '--no-dnp',
               '--output', str(staged), str(board)]
    subprocess.run(command, check=True)
    if sha256(board) != source_hash:
        raise ValueError('PCB changed during export; discard and retry: ' + name)
    data = step_data(staged)
    retained = step.exists() and step_data(step) == data
    if not retained:
        shutil.copyfile(staged, step)
    receipt = dict(schema=1, exporter='kicad-cli', board_sha256=source_hash,
                   step_sha256=sha256(step),
                   step_data_sha256=hashlib.sha256(data).hexdigest())
    receipt_path(step).write_text(json.dumps(receipt, indent=2) + '\n')
    verify_export(board, step)
    print(f'{name}: source-bound export verified; existing STEP retained={retained}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--board', choices=BOARDS, action='append')
    parser.add_argument('--kicad-cli', default='/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli')
    args = parser.parse_args()
    staging = Path.home() / '.codex/artifacts/armothy/geometry-toolkit/pcb-exports' / uuid.uuid4().hex
    staging.mkdir(parents=True)
    for name in args.board or BOARDS:
        export_one(name, args.kicad_cli, staging)


if __name__ == '__main__':
    main()
