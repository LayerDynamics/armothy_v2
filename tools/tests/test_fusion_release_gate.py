"""Contract checks for the fail-closed Fusion print release gate."""

import sys
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_current import CANONICAL_LINEAGE, check_fusion_release, check_step_fusion_release, digest
import release_package


VERSION = "urn:adsk.wipprod:fs.file:vf.test?version=8"
HASH = "a" * 64


def package():
    release = {
        "lineage": "urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA",
        "version_id": VERSION, "version_number": 8,
        "reopened": True, "motion_verified": True,
        "mesh_units": "mm",
        "joint_signature_sha256": HASH, "motion_link_signature_sha256": HASH,
        "fusion_export_sha256": HASH,
        "parts": {
            "a.stl": {"version_id": VERSION, "occurrence": "Base+a",
                      "body": "BodyA", "body_revision_id": "rev-a", "mesh_sha256": "b" * 64},
            "b.stl": {"version_id": VERSION, "occurrence": "Segment+b",
                      "body": "BodyB", "body_revision_id": "rev-b", "mesh_sha256": "c" * 64}},
        "orca_jobs": {"plate.3mf": {"version_id": VERSION, "sha256": "d" * 64,
                                    "sliced": True,
                                    "input_meshes": {"a.stl": "b" * 64, "b.stl": "c" * 64}}},
    }
    return {"fusion_export_sha256": HASH,
            "stl_by_part": {"a": {"file": "a.stl", "sha256": "b" * 64},
                            "b": {"file": "b.stl", "sha256": "c" * 64}},
            "groups": [{"file": "plate.3mf", "sha256": "d" * 64, "parts": ["a", "b"]}],
            "fusion_release": release}


class ReleaseGateTests(unittest.TestCase):
    def errors(self, manifest):
        errors = []
        check_fusion_release(manifest, errors)
        return errors

    def test_complete_release_passes(self):
        self.assertEqual([], self.errors(package()))

    def test_missing_release_fails(self):
        manifest = package()
        del manifest["fusion_release"]
        self.assertIn("No verified Fusion release", self.errors(manifest)[0])

    def test_unsaved_or_unreopened_release_fails(self):
        manifest = package()
        manifest["fusion_release"]["reopened"] = False
        self.assertTrue(self.errors(manifest))

    def test_changed_stl_or_stale_orca_input_fails(self):
        manifest = package()
        manifest["stl_by_part"]["a"]["sha256"] = "e" * 64
        self.assertTrue(self.errors(manifest))
        manifest = package()
        manifest["fusion_release"]["orca_jobs"]["plate.3mf"]["input_meshes"]["a.stl"] = "e" * 64
        self.assertTrue(self.errors(manifest))

    def test_duplicate_fusion_body_fails(self):
        manifest = package()
        manifest["fusion_release"]["parts"]["b.stl"]["occurrence"] = "Base+a"
        manifest["fusion_release"]["parts"]["b.stl"]["body"] = "BodyA"
        self.assertTrue(self.errors(manifest))

    def test_user_owned_slicing_publishes_native_inputs_and_preserves_orca(self):
        with tempfile.TemporaryDirectory() as temporary:
            base=Path(temporary);root=base/'project';stage=base/'stage'
            for path in (root/'CAD',root/'Print/STL',root/'Print/Orca',stage):path.mkdir(parents=True)
            (root/'CAD/Armothy.f3d').write_bytes(b'old native archive')
            (root/'Print/STL/a.stl').write_bytes(b'old mesh')
            job=root/'Print/Orca/plate.3mf';job.write_bytes(b'preserve user Orca project')
            (stage/'Armothy.f3d').write_bytes(b'verified native archive')
            (stage/'a.stl').write_bytes(b'verified native mesh')
            receipt=package()['fusion_release']
            receipt['fusion_export_sha256']=release_package.digest(stage/'Armothy.f3d')
            receipt['parts']={'a.stl':{**receipt['parts']['a.stl'],'mesh_sha256':release_package.digest(stage/'a.stl')}}
            (stage/'fusion_export_receipt.json').write_text(json.dumps(receipt))
            manifest=package();manifest['stl_by_part'].pop('b');manifest['groups'][0].update(parts=['a'],embedded_gcode_plates=1)
            path=root/'Print/Orca/manifest.json';path.write_text(json.dumps(manifest))
            with patch.object(release_package,'ROOT',root),patch.object(release_package,'STAGE',stage), \
                 patch.object(release_package,'MANIFEST',path), \
                 patch.object(release_package,'diagnostic_path',side_effect=lambda name:base/'evidence'/name):
                release_package.install_stls()
            self.assertEqual((root/'Print/STL/a.stl').read_bytes(),b'verified native mesh')
            self.assertEqual((root/'CAD/Armothy.f3d').read_bytes(),b'verified native archive')
            self.assertEqual(job.read_bytes(),b'preserve user Orca project')
            manifest=json.loads(path.read_text())
            self.assertEqual(manifest['fusion_release']['status'],'awaiting_user_slicing')
            self.assertTrue(any('user-owned slicing' in message for message in self.errors(manifest)))

    def test_failed_final_check_restores_previous_package(self):
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            root, work, stage = base / "project", base / "work", base / "work/stage"
            (root / "CAD").mkdir(parents=True)
            (root / "Print/STL").mkdir(parents=True)
            (root / "Print/Orca").mkdir(parents=True)
            stage.mkdir(parents=True)
            old_files = {root / "CAD/Armothy.f3d": b"old archive",
                         root / "Print/STL/a.stl": b"old mesh",
                         root / "Print/Orca/plate.3mf": b"old job"}
            for path, data in old_files.items():
                path.write_bytes(data)
            manifest_path = root / "Print/Orca/manifest.json"
            manifest = {"stl_by_part": {"a": {"file": "a.stl", "quantity": 1, "sha256": "old"}},
                        "groups": [{"file": "plate.3mf", "parts": ["a"], "sha256": "old",
                                    "embedded_gcode_plates": 1}],
                        "package_physical_plates": 1, "source_overrides": {},
                        "fusion_export_sha256": "old"}
            manifest_path.write_text(json.dumps(manifest))
            old_manifest = manifest_path.read_bytes()
            new_files = {stage / "Armothy.f3d": b"new archive",
                         stage / "a.stl": b"new mesh",
                         stage / "plate.3mf": b"new job"}
            for path, data in new_files.items():
                path.write_bytes(data)
            receipt = {**package()["fusion_release"],
                       "fusion_export_sha256": release_package.digest(stage / "Armothy.f3d")}
            receipt["parts"] = {"a.stl": {**receipt["parts"]["a.stl"],
                                         "mesh_sha256": release_package.digest(stage / "a.stl")}}
            (stage / "fusion_export_receipt.json").write_text(json.dumps(receipt))
            (stage / "orca_slice_receipt.json").write_text(json.dumps({
                "plate.3mf": {"sha256": release_package.digest(stage / "plate.3mf"),
                              "version_id": VERSION, "sliced": True, "embedded_gcode_plates": 1,
                              "input_meshes": {"a.stl": release_package.digest(stage / "a.stl")}}}))
            with patch.object(release_package, "ROOT", root), patch.object(release_package, "WORK", work), \
                 patch.object(release_package, "STAGE", stage), patch.object(release_package, "MANIFEST", manifest_path), \
                 patch.object(release_package, "check", side_effect=SystemExit("failed")):
                with self.assertRaises(SystemExit):
                    release_package.finalize()
            for path, data in old_files.items():
                self.assertEqual(path.read_bytes(), data)
            self.assertEqual(manifest_path.read_bytes(), old_manifest)


class StepReleaseGateTests(unittest.TestCase):
    def _make_step_env(self, base: Path):
        orca = base / "Print/Orca"
        cad = base / "CAD/UR_Coaxial"
        orca.mkdir(parents=True)
        cad.mkdir(parents=True)
        f3d = cad / "Armothy_UR_Coaxial_Modular_Full_6DOF.f3d"
        f3d.write_bytes(b"fake-f3d-v19")
        f3d_sha = digest(f3d)
        step = cad / "part_a.step"
        step.write_bytes(b"fake-step-a")
        step_sha = digest(step)
        manifest = {
            "fusion_export_sha256": f3d_sha,
            "fusion_release": {
                "lineage": CANONICAL_LINEAGE,
                "version_number": 19,
                "fusion_export_sha256": f3d_sha,
                "status": "awaiting_user_slicing",
                "orca_jobs": {},
            },
            "step_by_part": {
                "part_a": {"file": "../../CAD/UR_Coaxial/part_a.step", "quantity": 1, "sha256": step_sha}
            },
            "groups": [{"plate_group": "Plate_A", "parts": ["part_a"]}],
        }
        return orca, f3d, step_sha, manifest

    def test_step_awaiting_user_slicing_passes_default_and_fails_strict(self):
        with tempfile.TemporaryDirectory() as td:
            orca, f3d, _, manifest = self._make_step_env(Path(td))
            errors: list[str] = []
            meta = check_step_fusion_release(manifest, f3d, orca, errors, require_sliced=False)
            self.assertEqual([], errors)
            self.assertEqual("awaiting_user_slicing", meta["slicing_status"])
            self.assertEqual(19, meta["fusion_version"])
            self.assertEqual(0, meta["orca_3mf_files"])

            strict_errors: list[str] = []
            check_step_fusion_release(manifest, f3d, orca, strict_errors, require_sliced=True)
            self.assertTrue(any("awaiting_user_slicing" in e for e in strict_errors))

    def test_step_detects_f3d_hash_lineage_and_version_errors(self):
        with tempfile.TemporaryDirectory() as td:
            orca, f3d, _, manifest = self._make_step_env(Path(td))
            f3d.write_bytes(b"mutated-f3d")
            errors: list[str] = []
            check_step_fusion_release(manifest, f3d, orca, errors)
            self.assertTrue(any(".f3d archive changed" in e for e in errors))

        with tempfile.TemporaryDirectory() as td:
            orca, f3d, _, manifest = self._make_step_env(Path(td))
            manifest["fusion_release"]["lineage"] = "urn:adsk.wipprod:dm.lineage:WRONG"
            manifest["fusion_release"]["version_number"] = 0
            errors = []
            check_step_fusion_release(manifest, f3d, orca, errors)
            self.assertTrue(any("lineage is wrong" in e for e in errors))
            self.assertTrue(any("version_number" in e for e in errors))

    def test_step_requires_awaiting_status_when_no_3mf_exists(self):
        with tempfile.TemporaryDirectory() as td:
            orca, f3d, _, manifest = self._make_step_env(Path(td))
            manifest["fusion_release"]["status"] = "sliced"
            errors: list[str] = []
            check_step_fusion_release(manifest, f3d, orca, errors)
            self.assertTrue(any("awaiting_user_slicing" in e for e in errors))

    def test_step_qualified_3mf_release_verifies_provenance(self):
        with tempfile.TemporaryDirectory() as td:
            orca, f3d, step_sha, manifest = self._make_step_env(Path(td))
            plate = orca / "Plate_A.3mf"
            plate.write_bytes(b"sliced-3mf-data")
            plate_sha = digest(plate)
            manifest["groups"][0].update({"file": "Plate_A.3mf", "sha256": plate_sha})
            manifest["fusion_release"].update({
                "status": "qualified",
                "reopened": True,
                "motion_verified": True,
                "orca_jobs": {
                    "Plate_A.3mf": {
                        "sha256": plate_sha,
                        "version_number": 19,
                        "sliced": True,
                        "input_steps": {"part_a.step": step_sha},
                    }
                },
            })
            errors: list[str] = []
            meta = check_step_fusion_release(manifest, f3d, orca, errors, require_sliced=True)
            self.assertEqual([], errors)
            self.assertEqual("sliced_verified", meta["slicing_status"])

            # Mutating the .3mf file must fail verification
            plate.write_bytes(b"tampered-3mf")
            errors = []
            check_step_fusion_release(manifest, f3d, orca, errors, require_sliced=True)
            self.assertTrue(any("Orca .3mf changed" in e for e in errors))


if __name__ == "__main__":
    unittest.main()
