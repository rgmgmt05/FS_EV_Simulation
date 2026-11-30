"""Mutation controls for the Full coupling generator contract audit."""

from copy import deepcopy
import importlib.util
from pathlib import Path
import unittest

SCRIPT=Path(__file__).with_name("audit_full_coupling_contract.py")
spec=importlib.util.spec_from_file_location("audit_full_coupling_contract",SCRIPT)
audit=importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


class FullCouplingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sources={p: (audit.ROOT/p).read_text(encoding="utf-8-sig")
                     for p in audit.SOURCES}

    def mutate(self, name, old, new):
        source=deepcopy(self.sources)
        self.assertIn(old,source[name])
        source[name]=source[name].replace(old,new,1)
        return audit.check_sources(source)

    def test_pinned_candidate_source_contract(self):
        report=audit.check_sources(self.sources)
        self.assertEqual(report["status"],"OFFLINE_PASS",report["faults"])
        self.assertEqual(report["matlab"],"NOT_RUN")
        self.assertEqual(len(report["chart_checks"]),5)

    def test_bad_contact_channel_detected(self):
        report=self.mutate("+fsd/multibodySignals.m",'"Tires/3","Native_Hubs"',
                           '"Tires/2","Native_Hubs"')
        self.assertEqual(report["status"],"FAIL")
        self.assertTrue(any("Body_Loads" in x for x in report["faults"]))

    def test_missing_wrench_frame_detected(self):
        report=self.mutate("+fsd/multibodySignals.m",
                           'physical(frame,"F",wrench,"F")',
                           'physical(frame,"F",wrench,"MISSING")')
        self.assertEqual(report["status"],"FAIL")

    def test_detached_spring_detected(self):
        report=self.mutate("+fsd/multibodySignals.m",
                           'physical(anchor,"F",spring,"B")',
                           'physical(anchor,"F",spring,"detached")')
        self.assertEqual(report["status"],"FAIL")

    def test_chassis_sixdof_removed_detected(self):
        report=self.mutate("+fsd/multibody.m",
                           'joint(mb,"Chassis_6DOF",SixDofJoint',
                           'joint(mb,"Chassis_6DOF",WeldJoint')
        self.assertEqual(report["status"],"FAIL")

    def test_diagram_measurement_ports_omitted_detected(self):
        report=self.mutate("+fsd/multibody.m",
                           'emitDiagramPorts=model~=""',
                           'emitDiagramPorts=model==""')
        self.assertEqual(report["status"],"FAIL")

    def test_body_integrator_duplicate_state_owner_detected(self):
        report=self.mutate("fs_build_detailed.m",
                           'rates=["Front_Spin/1","Battery/1"]',
                           'rates=["Body_Dynamics/1","Front_Spin/1","Battery/1"]')
        self.assertEqual(report["status"],"FAIL")

    def test_missing_tire_ground_gap_detected(self):
        report=self.mutate("+fsd/nativeTires.m",
                           'if k(i,3)<=0','if false')
        self.assertEqual(report["status"],"FAIL")

    def test_wrong_front_spin_sign_detected(self):
        report=self.mutate("+fsd/frontSpin.m",
                           'rate=(tr(1:2,4)-br(1:2))/p.wheelJ',
                           'rate=(tr(1:2,4)+br(1:2))/p.wheelJ')
        self.assertEqual(report["status"],"FAIL")

    def test_chart_argument_order_detected(self):
        report=self.mutate("+fsd/multibodySignals.m",
                           '["State_Assembly","Native_Hubs","Driver","Cfg","P","TireMap"]',
                           '["Native_Hubs","State_Assembly","Driver","Cfg","P","TireMap"]')
        self.assertEqual(report["status"],"FAIL")
        self.assertTrue(any("Tires" in x for x in report["faults"]))

    def test_unimportant_whitespace_is_ignored(self):
        source=deepcopy(self.sources)
        source["+fsd/frontSpin.m"]=source["+fsd/frontSpin.m"].replace(
            "rate=(tr(1:2,4)-br(1:2))/p.wheelJ",
            "rate = ( tr(1:2,4) - br(1:2) ) / p.wheelJ")
        self.assertEqual(audit.check_sources(source)["status"],"OFFLINE_PASS")


if __name__=="__main__":
    unittest.main()
