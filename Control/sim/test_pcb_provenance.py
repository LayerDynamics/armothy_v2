"""An edited PCB must never be certified by regenerating meshes of its old STEP."""
import hashlib
import json
import pytest
from pcb_provenance import sha256, step_data, receipt_path, verify_export


def source_pair(folder):
    board, step = folder / 'board.kicad_pcb', folder / 'board.step'
    board.write_text('source revision one')
    step.write_bytes(b'ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1=PRODUCT();\nENDSEC;\nEND-ISO-10303-21;\n')
    receipt_path(step).write_text(json.dumps(dict(schema=1, exporter='kicad-cli',
        board_sha256=sha256(board), step_sha256=sha256(step),
        step_data_sha256=hashlib.sha256(step_data(step)).hexdigest())))
    return board, step


def test_changed_pcb_cannot_reuse_step(tmp_path):
    board, step = source_pair(tmp_path)
    verify_export(board, step)
    board.write_text('source revision two: moved sensor')
    with pytest.raises(ValueError, match='provenance mismatch'):
        verify_export(board, step)


def test_changed_or_unreceipted_step_is_rejected(tmp_path):
    board, step = source_pair(tmp_path)
    step.write_bytes(step.read_bytes().replace(b'PRODUCT()', b'PRODUCT(1)'))
    with pytest.raises(ValueError, match='provenance mismatch'):
        verify_export(board, step)
    receipt_path(step).unlink()
    with pytest.raises(FileNotFoundError):
        verify_export(board, step)


def test_mesh_export_validates_sources_before_loading_cad(monkeypatch):
    import importlib.util
    from pathlib import Path
    path = Path(__file__).resolve().parents[2] / 'tools/vision_pcb_meshes.py'
    spec = importlib.util.spec_from_file_location('mesh_export_under_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    def stale(*args):
        raise ValueError('stale board must stop mesh generation')
    monkeypatch.setattr('pcb_provenance.verify_export', stale)
    with pytest.raises(ValueError, match='stale board'):
        module.export()
