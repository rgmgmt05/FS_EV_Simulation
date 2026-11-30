"""Source contract for opt-in Full spring preload matching and causal gate.

This runs without MATLAB; it verifies generator-to-simulation configuration
propagation, not Simscape mask compilation or vehicle dynamics.
"""

from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[1]
FILES=(
    "+fsd/multibodySignals.m", "fs_build_detailed.m", "+fsd/simulate.m",
    "fs_gate_b.m", "+fsd/checkSpringCausality.m", "tools/gate_b.py",
)


def source_contract(files):
    required={
        "+fsd/multibodySignals.m": (
            "naturalExpression=num2str(spring0,16)",
            "PreserveSpringPreload*(1/SpringScale-1)",
            "'NaturalLength',naturalExpression",
            "'SpringStiffness',stiffness",
            "physical(anchor,\"F\",spring,\"B\")",
            "physical(damper,\"F\",spring,\"F\")",
        ),
        "fs_build_detailed.m": (
            "assignin(ws,'PreserveSpringPreload',0)",
            "assignin(ws,'SpringScale',1)",
        ),
        "+fsd/simulate.m": (
            "settings.PreserveSpringPreload (1,1) double = 0",
            "'PreserveSpringPreload','ShaftInputFilter'",
            "natural(1:2)=nominal(1:2)+(natural(1:2)-nominal(1:2))/settings.SpringScale",
            "c.native.springPreloadCompensated=logical(settings.PreserveSpringPreload)",
            "c.native.springNominal=nominal.'",
            "assert(isfinite(settings.SpringScale) && settings.SpringScale>0",
        ),
        "fs_gate_b.m": (
            'elseif suite=="full-spring-causality"',
            "SpringScale=0.75,PreserveSpringPreload=1",
            "SpringScale=1.25,PreserveSpringPreload=1",
            "fsd.checkSpringCausality(normal,soft,stiff,{c0,c1,c2},folder)",
        ),
        "+fsd/checkSpringCausality.m": (
            "predicted=(natural-L).*k-Ldot.*d",
            "abs(preload-preload(1,:))",
            "differenceRms(4)>1.0",
            "differenceRms(1:3)",
            "r.chassisMotion(:,3)",
        ),
        "tools/gate_b.py": (
            '"full-spring-causality", "b2-full-compile"',
            'if suite in FULL_MODEL_SUITES:',
            "FULL_MODEL_START_BYTES = 6144 * MIB",
        ),
    }
    return [f"{name}: {needle}" for name, tokens in required.items()
            for needle in tokens if needle not in files[name]]


class SpringSourceContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sources={name:(ROOT/name).read_text(encoding="utf-8-sig")
                     for name in FILES}

    def mutate(self,name,needle,replacement):
        data=dict(self.sources)
        self.assertIn(needle,data[name])
        data[name]=data[name].replace(needle,replacement,1)
        return source_contract(data)

    def test_current_generator_and_execution_gate_consistent(self):
        self.assertEqual(source_contract(self.sources),[])

    def test_disabling_preload_formula_is_detected(self):
        self.assertTrue(self.mutate("+fsd/multibodySignals.m",
            "PreserveSpringPreload*(1/SpringScale-1)", "0*(1/SpringScale-1)"))

    def test_wrong_default_changes_legacy_mode_and_is_detected(self):
        self.assertTrue(self.mutate("fs_build_detailed.m",
            "assignin(ws,'PreserveSpringPreload',0)",
            "assignin(ws,'PreserveSpringPreload',1)"))

    def test_bad_natural_length_postprocessing_is_detected(self):
        self.assertTrue(self.mutate("+fsd/simulate.m",
            "/settings.SpringScale", "*settings.SpringScale"))

    def test_sensor_disconnect_is_detected(self):
        self.assertTrue(self.mutate("+fsd/multibodySignals.m",
            'physical(anchor,"F",spring,"B")',
            'physical(anchor,"F",spring,"BROKEN")'))

    def test_unprotected_full_causality_gate_is_detected(self):
        self.assertTrue(self.mutate("tools/gate_b.py",
            '"full-spring-causality", "b2-full-compile"',
            '"b2-full-compile"'))

    def test_force_law_sign_inversion_is_detected(self):
        self.assertTrue(self.mutate("+fsd/checkSpringCausality.m",
            "predicted=(natural-L).*k-Ldot.*d",
            "predicted=(L-natural).*k+Ldot.*d"))


if __name__=="__main__":
    unittest.main()
