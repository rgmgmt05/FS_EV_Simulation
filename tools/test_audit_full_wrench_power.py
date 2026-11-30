"""Synthetic fixture tests for exported Full wrench power audits."""

import csv
import importlib.util
from pathlib import Path
import tempfile
import unittest

FILE=Path(__file__).with_name("audit_full_wrench_power.py")
spec=importlib.util.spec_from_file_location("audit_full_wrench_power",FILE)
audit=importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


class FullWrenchTests(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.file=Path(temp.name)/"trace.csv"

    def row(self,time,req_force=0.0,applied_force=0.0,front_v=2.0,
            chassis_req_mz=0.0,chassis_applied_mz=0.0,chassis_omega_z=0.0):
        data={"time_s":time}
        data.update({f"requested_{i}":0.0 for i in range(30)})
        data.update({f"applied_{i}":0.0 for i in range(30)})
        data.update({f"hub_{i}":0.0 for i in range(72)})
        data.update({f"chassis_{i}":0.0 for i in range(18)})
        data["requested_0"]=req_force
        data["applied_0"]=applied_force
        data["hub_3"]=front_v
        data["requested_29"]=chassis_req_mz
        data["applied_29"]=chassis_applied_mz
        data["chassis_17"]=chassis_omega_z
        return data

    def save(self,rows):
        with self.file.open("w",newline="",encoding="utf-8") as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    def test_equal_requested_applied_produces_zero_work(self):
        self.save([self.row(0,10,10),self.row(1,10,10)])
        report=audit.audit_file(self.file,0.0,0.0)
        self.assertEqual(report["status"],"PASS")
        self.assertEqual(report["absolute_net_mismatch_energy_J"],0)

    def test_force_filter_measures_signed_and_absolute_work(self):
        self.save([self.row(10,10,14),self.row(11,10,14)])
        report=audit.audit_file(self.file)
        self.assertEqual(report["status"],"ANALYSIS_ONLY")
        self.assertEqual(report["duration_s"],1)
        self.assertAlmostEqual(report["peak_net_power_mismatch_W"],8)
        self.assertAlmostEqual(report["signed_net_mismatch_energy_J"],8)
        self.assertAlmostEqual(report["absolute_net_mismatch_energy_J"],8)
        self.assertAlmostEqual(report["requested_boundary_abs_energy_J"],20)
        self.assertAlmostEqual(report["relative_abs_net_mismatch"],0.4)
        self.assertAlmostEqual(report["per_port_absolute_mismatch_energy_J"]["FL"],8)

    def test_chassis_torque_uses_world_angular_velocity(self):
        self.save([self.row(0,0,0,chassis_req_mz=4,chassis_applied_mz=6,
                                chassis_omega_z=3),
                   self.row(2,0,0,chassis_req_mz=4,chassis_applied_mz=6,
                                chassis_omega_z=3)])
        report=audit.audit_file(self.file)
        self.assertAlmostEqual(report["signed_net_mismatch_energy_J"],12)
        self.assertAlmostEqual(report["per_port_absolute_mismatch_energy_J"]["Chassis"],12)

    def test_absolute_mismatch_catches_sign_cancellation(self):
        self.save([self.row(0,0,4),self.row(1,0,-4)])
        report=audit.audit_file(self.file)
        self.assertAlmostEqual(report["signed_net_mismatch_energy_J"],0)
        self.assertAlmostEqual(report["absolute_net_mismatch_energy_J"],8)

    def test_thresholds_are_not_implicit(self):
        self.save([self.row(0,10,14),self.row(1,10,14)])
        self.assertEqual(audit.audit_file(self.file,10,1)["status"],"PASS")
        self.assertEqual(audit.audit_file(self.file,5,1)["status"],"FAIL")
        self.assertEqual(audit.audit_file(self.file,10,0.1)["status"],"FAIL")

    def test_invalid_time_rejected(self):
        self.save([self.row(1),self.row(1)])
        with self.assertRaises(ValueError):
            audit.audit_file(self.file)

    def test_nonfinite_data_rejected(self):
        self.save([self.row(0),self.row(1,applied_force=float("nan"))])
        with self.assertRaises(ValueError):
            audit.audit_file(self.file)

    def test_missing_columns_rejected(self):
        self.file.write_text("time_s,requested_0\n0,3\n1,4\n",encoding="utf-8")
        with self.assertRaises(ValueError):
            audit.audit_file(self.file)


if __name__=="__main__":
    unittest.main()
