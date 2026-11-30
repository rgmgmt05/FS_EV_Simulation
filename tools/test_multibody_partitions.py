"""Off-host R2025b native partition topology regression and negative controls."""
import importlib.util
from pathlib import Path
import unittest

FILE=Path(__file__).with_name("audit_multibody_partitions.py")
spec=importlib.util.spec_from_file_location("audit_multibody_partitions",FILE)
audit=importlib.util.module_from_spec(spec)
import sys
sys.modules[spec.name]=audit
spec.loader.exec_module(audit)


class PartitionTopologyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source=audit.SOURCE.read_text(encoding="utf-8-sig")
        cls.fixture=audit.GEOMETRY.read_text(encoding="utf-8-sig")

    def test_actual_generator_has_scope_guarded_rack(self):
        self.assertEqual(audit.source_contract(self.source,self.fixture), [])

    def test_full_four_corner_physics_inventory_unchanged(self):
        four=audit.expected("four")
        self.assertEqual(four.corners, audit.CORNERS)
        self.assertEqual((four.moving_bodies,four.joints), (26,38))
        self.assertEqual(four.model_components,86)
        self.assertTrue(four.steering_rack)

    def test_chassis_only_omits_free_steering_rack(self):
        chassis=audit.expected("chassis")
        self.assertFalse(chassis.steering_rack)
        self.assertEqual((chassis.moving_bodies,chassis.joints,
                          chassis.model_components), (1,1,4))

    def test_rear_scopes_omit_steering_mechanism(self):
        for name,count in (("rear-left",1),("rear-pair",2)):
            value=audit.expected(name)
            self.assertFalse(value.steering_rack)
            self.assertEqual(value.moving_bodies,1+6*count)
            self.assertEqual(value.joints,1+9*count)
            self.assertEqual(value.model_components,4+20*count)

    def test_front_scopes_preserve_rack_and_steering_joint(self):
        for name,count in (("front-left",1),("front-pair",2)):
            value=audit.expected(name)
            self.assertTrue(value.steering_rack)
            self.assertEqual(value.model_components,6+20*count)

    def test_rack_unconditionally_instantiated_is_detected(self):
        source=self.source.replace(
            'if hasFront\n    addComponent(mb,"Steering_Rack",rack);',
            'if true\n    addComponent(mb,"Steering_Rack",rack);')
        self.assertTrue(audit.source_contract(source,self.fixture))

    def test_omitting_lumped_rack_mass_compensation_is_detected(self):
        source=self.source.replace(
            'double(hasFront)*c.native.rackMass', 'c.native.rackMass')
        self.assertTrue(audit.source_contract(source,self.fixture))

    def test_fixture_without_runtime_rack_check_is_detected(self):
        fixture=self.fixture.replace(
            'actualRack==expectRack && actualPrismatic==expectRack',
            'true')
        self.assertTrue(audit.source_contract(self.source,fixture))

    def test_scope_names_do_not_silently_change(self):
        with self.assertRaises(ValueError):
            audit.expected("all-possible")
        self.assertEqual(len(audit.SCOPES),6)


if __name__=="__main__":
    unittest.main()
