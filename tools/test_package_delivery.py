import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import zipfile

import gate_a
import gate_b
import package_delivery


class PackageDeliveryTests(unittest.TestCase):
    def test_checked_snapshot_without_git_and_event_input(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            data = root / "fs_event_run.m"
            data.write_text("% package fixture", encoding="utf-8")
            manifest = {"revision": "0" * 40, "files": {data.name: package_delivery.digest(data)}}
            (root / "DELIVERY_MANIFEST.json").write_text(json.dumps(manifest), encoding="utf-8")
            request_file = root / "event.json"
            request_file.write_text(json.dumps({"event": "acceleration", "parameters": {"chainRatio": 3.74}}),
                                    encoding="utf-8")
            with patch.object(gate_a, "ROOT", root):
                _, snapshot, evidence = gate_a.prepare_delivery("gate-b", gate_b.ENTRY_FILE, "test entry")
                request, inputs = gate_b.read_event_request(request_file)
                gate_b.copy_event_request(snapshot, request, inputs)
                self.assertEqual(evidence["input"], "delivery_manifest")
                self.assertEqual((snapshot / data.name).read_bytes(), data.read_bytes())
                copied = json.loads((snapshot / "full-event-input.json").read_text(encoding="utf-8"))
                self.assertEqual(copied, {"event": "acceleration", "parameters": {"chainRatio": 3.74}, "custom": False})
                data.write_text("% modified", encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
                    gate_a.prepare_delivery("gate-b", gate_b.ENTRY_FILE, "test entry")

    def test_archive_is_relocatable_and_rejects_traversal(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            staging = root / "stage"
            staging.mkdir()
            (staging / "resources").mkdir()
            (staging / "FS EV.prj").write_text("project", encoding="utf-8")
            archive = root / "sample.zip"
            package_delivery.pack(staging, archive, "0" * 40)
            package_delivery.extract(archive, root / "clean path")
            self.assertEqual((root / "clean path" / "FS EV.prj").read_text(), "project")
            forged = root / "bad.zip"
            with zipfile.ZipFile(forged, "w") as zip_file:
                zip_file.writestr("DELIVERY_MANIFEST.json", json.dumps({"files": {"../escape": ""}}))
                zip_file.writestr("../escape", "unsafe")
            with self.assertRaisesRegex(ValueError, "Invalid delivery member"):
                package_delivery.extract(forged, root / "rejected")
            self.assertFalse((root / "escape").exists())


if __name__ == "__main__":
    unittest.main()
