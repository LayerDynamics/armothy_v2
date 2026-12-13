"""Bind a KiCad source revision to its generated STEP, independently of meshes."""
import hashlib
import json
from pathlib import Path


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def step_data(path):
    data = Path(path).read_bytes()
    start = data.find(b'\nDATA;')
    if start < 0 or not data.rstrip().endswith(b'END-ISO-10303-21;'):
        raise ValueError('Incomplete STEP export: ' + str(path))
    return data[start:]


def receipt_path(step):
    return Path(str(step) + '.source.json')


def verify_export(board, step):
    """Reject changed boards, changed STEPs, and missing export receipts."""
    receipt = json.loads(receipt_path(step).read_text())
    if (receipt.get('schema') != 1 or receipt.get('exporter') != 'kicad-cli'
            or receipt.get('board_sha256') != sha256(board)
            or receipt.get('step_sha256') != sha256(step)
            or receipt.get('step_data_sha256') != hashlib.sha256(step_data(step)).hexdigest()):
        raise ValueError('PCB/STEP export provenance mismatch; run tools/export_vision_pcbs.py')
    return receipt
