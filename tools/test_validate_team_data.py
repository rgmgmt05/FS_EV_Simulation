import csv
import hashlib
import json
import math
from pathlib import Path
import tempfile
import unittest

from compare_holdout import CHANNELS, assess
from validate_team_data import DEFAULT_CONFIG, LAYOUTS, stage_parameters, validate


class TeamDataTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.manifest = self.root / "manifest.json"
        self.data = {"schema_version": 1, "dataset_id": "synthetic-test", "sources": {}, "tables": {}}
        self.source("example", "measurement")
        self.table("parameters", ["name", "value", "unit", "uncertainty", "source_id"],
                   [["mass", 280, "kg", 1, "example"]])

    def descriptor(self, path):
        return {"path": path.name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}

    def source(self, name, kind):
        path = self.root / (name + ".txt")
        path.write_text("Synthetic test artifact", encoding="utf-8")
        self.data["sources"][name] = {"kind": kind, "reference": "unit test", **self.descriptor(path)}

    def table(self, name, columns, rows):
        path = self.root / (name + ".csv")
        with path.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(columns)
            writer.writerows(rows)
        self.data["tables"][name] = self.descriptor(path)
        return path

    def checked(self):
        self.manifest.write_text(json.dumps(self.data), encoding="utf-8")
        return validate(self.manifest)

    def run_table(self, identities):
        names, quantities = LAYOUTS["runs"]
        columns = names.split() + quantities.split() + ["source_id"]
        rows = [[run, role, t, 1, 2, 10, 0, 0, 8, 8, 8, 8, 0.8, 350, source]
                for run, role, t, source in identities]
        self.table("runs", columns, rows)

    def test_stage_preserves_order_and_existing_file(self):
        model_data = self.checked()
        staged = self.root / "candidate.csv"
        stage_parameters(model_data, staged)
        with staged.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        with (DEFAULT_CONFIG / "parameters.csv").open(newline="", encoding="utf-8") as stream:
            original = list(csv.DictReader(stream))
        self.assertEqual([row["name"] for row in rows], [row["name"] for row in original])
        self.assertEqual(rows[0], original[0])
        mass = next(row for row in rows if row["name"] == "mass")
        self.assertEqual((mass["value"], mass["status"], mass["basis"]),
                         ("280", "measured", "synthetic-test:example"))
        with self.assertRaises(FileExistsError):
            stage_parameters(model_data, staged)

    def test_recognizes_all_measurement_table_types(self):
        texts = {
            "hardpoints": ("Front", "hub"), "damper": ("FL",), "gear_chain": ("chain",),
            "battery": ("pulse-1",),
        }
        for table, (text, numeric) in LAYOUTS.items():
            if table == "runs":
                continue
            self.table(table, text.split() + numeric.split() + ["source_id"],
                       [[*texts.get(table, ()), *[0.8 if name in {"soc", "efficiency"} else 1
                                               for name in numeric.split()], "example"]])
        self.run_table([("cal", "calibration", 0, "example"), ("held", "holdout", 0, "example")])
        data = self.checked()
        self.assertEqual(set(data["table_rows"]), {"parameters", *LAYOUTS})
        self.assertEqual(data["run_roles"], {"cal": "calibration", "held": "holdout"})

    def test_rejects_wrong_unit_and_nonphysical_inertia(self):
        columns = ["name", "value", "unit", "uncertainty", "source_id"]
        self.table("parameters", columns, [["mass", 280, "lb", 1, "example"]])
        with self.assertRaisesRegex(ValueError, "Unexpected unit"):
            self.checked()
        self.table("parameters", columns, [["mass", -2, "kg", 1, "example"]])
        with self.assertRaisesRegex(ValueError, "positive"):
            self.checked()

    def test_requires_verified_files_below_manifest(self):
        self.data["tables"]["parameters"]["path"] = "../parameters.csv"
        with self.assertRaisesRegex(ValueError, "local relative"):
            self.checked()
        self.data["tables"]["parameters"]["path"] = "parameters.csv"
        (self.root / "parameters.csv").write_text("wrong content", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
            self.checked()

    def test_run_requires_time_order_and_separate_roles(self):
        self.run_table([("test", "calibration", 0, "example"), ("test", "holdout", 1, "example")])
        with self.assertRaisesRegex(ValueError, "Mixed role"):
            self.checked()
        self.run_table([("test", "holdout", 1, "example"), ("test", "holdout", 1, "example")])
        with self.assertRaisesRegex(ValueError, "Non-increasing"):
            self.checked()
        self.source("estimate", "engineering-estimate")
        self.run_table([("test", "holdout", 0, "estimate")])
        with self.assertRaisesRegex(ValueError, "measurement provenance"):
            self.checked()

    def test_rejects_wrong_hardpoint_and_invalid_soc(self):
        self.table("hardpoints", "axle point x_m y_m z_m uncertainty_m source_id".split(),
                   [["Front", "does-not-exist", 1, 1, 1, 0.001, "example"]])
        with self.assertRaisesRegex(ValueError, "hardpoint"):
            self.checked()
        self.data["tables"].pop("hardpoints")
        self.table("battery", "test_id time_s soc temperature_c current_a voltage_v source_id".split(),
                   [["pulse", 0, 80, 25, 0, 350, "example"]])
        with self.assertRaisesRegex(ValueError, "fraction"):
            self.checked()

    def holdout_inputs(self, role="holdout"):
        self.run_table([("test", role, 0, "example"), ("test", role, 1, "example")])
        self.checked()
        config = self.root / "acceptance.json"
        config.write_text(json.dumps({"max_sample_gap_s": 1.0, "channels": {
            channel: {"max_rmse": 0.6, "max_abs": 0.9} for channel in CHANNELS
        }}), encoding="utf-8")
        prediction = self.table("prediction", ["time_s", *CHANNELS],
                                [[t, x, 2, 10, 0, 0, 8, 8, 8, 8, 0.8, 350]
                                 for t, x in [(0, 1), (0.5, 2), (1, 1)]])
        del self.data["tables"]["prediction"]
        return prediction, config

    def test_holdout_quantifies_between_measurement_samples(self):
        prediction, config = self.holdout_inputs()
        result = assess(self.manifest, "test", prediction, config)
        self.assertEqual(result["status"], "FAIL")
        self.assertAlmostEqual(result["channels"]["x_m"]["rmse"], math.sqrt(1 / 3))
        self.assertEqual(result["channels"]["x_m"]["max_abs"], 1)
        self.assertEqual(result["channels"]["pack_power_w"]["rmse"], 0)
        self.assertEqual(result["sha256"]["prediction"], self.descriptor(prediction)["sha256"])
        prediction.write_text(prediction.read_text().replace("0.5,2,", "0.5,1,"), encoding="utf-8")
        self.assertEqual(assess(self.manifest, "test", prediction, config)["status"], "PASS")

    def test_holdout_rejects_calibration_and_incomplete_predictions(self):
        prediction, config = self.holdout_inputs("calibration")
        with self.assertRaisesRegex(ValueError, "designated holdout"):
            assess(self.manifest, "test", prediction, config)
        prediction, config = self.holdout_inputs()
        prediction.write_text("\n".join(prediction.read_text().splitlines()[:-1]), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "complete measurement"):
            assess(self.manifest, "test", prediction, config)


if __name__ == "__main__":
    unittest.main()
