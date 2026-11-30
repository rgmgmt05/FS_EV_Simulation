"""Static structural inventory for R2025b native Full Multibody partitions.

Counts are derived from the checked-in native generator's component recipe;
this is a scope and complexity oracle, NOT runtime or measured memory usage.
"""
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "+fsd" / "multibody.m"
GEOMETRY = ROOT / "tools" / "verify_gate_b2_geometry.m"
CORNERS = ("FL", "FR", "RL", "RR")
SCOPES = {
    "chassis": (),
    "front-left": ("FL",),
    "rear-left": ("RL",),
    "front-pair": ("FL", "FR"),
    "rear-pair": ("RL", "RR"),
    "four": CORNERS,
}


@dataclass(frozen=True)
class Inventory:
    corners: tuple[str, ...]
    steering_rack: bool
    moving_bodies: int
    joints: int
    rigid_transforms: int
    probe_transforms: int
    model_components: int


def expected(scope):
    if scope not in SCOPES:
        raise ValueError("Unsupported native geometry scope: " + scope)
    corners = SCOPES[scope]
    n = len(corners)
    front = any(corner in ("FL", "FR") for corner in corners)
    # Chassis is always present. Each fully spatial corner retains
    # lower/upper wishbone, upright, rocker, two physical rod bodies;
    # 9 joints + 2 rod-axis rigid transforms + 3 probe transforms.
    bodies = 1 + 6 * n + int(front)
    joints = 1 + 9 * n + int(front)
    rigid_transforms = 2 * n
    probes = 1 + 3 * n
    return Inventory(
        corners, front, bodies, joints,
        rigid_transforms, probes,
        1 + bodies + joints + rigid_transforms + probes,
    )


REQUIRED = (
    "hasFront=any(active<=2)",
    'sprung=p.mass-2*(p.muF+p.muR)-double(hasFront)*c.native.rackMass',
    "if hasFront\n    frame(chassis,\"RackGuide\"",
    "if hasFront\n    addComponent(mb,\"Steering_Rack\",rack);",
    'joint(mb,"Rack_Prismatic",PrismaticJoint',
    'if isFront\n',
    'for i=active\n',
    'joint(mb,tag+"_Lower_Hinge",RevoluteJoint',
    'joint(mb,tag+"_Upper_Hinge",RevoluteJoint',
    'joint(mb,tag+"_Rocker_Hinge",RevoluteJoint',
    'joint(mb,tag+"_Lower_Ball",SphericalJoint',
    'joint(mb,tag+"_Upper_Ball",SphericalJoint',
    'rod(mb,tag+"_Tie_Rod"',
    'rod(mb,tag+"_Pushrod"',
    'joint(mb,name+"_Universal",UniversalJoint',
    'joint(mb,name+"_Ball",SphericalJoint',
)


def source_contract(source=None, fixture=None):
    if source is None:
        source = SOURCE.read_text(encoding="utf-8-sig")
    if fixture is None:
        fixture = GEOMETRY.read_text(encoding="utf-8-sig")
    missing = [value for value in REQUIRED if value not in source]
    if 'expectRack=any(ismember(corners,["FL","FR"]))' not in fixture:
        missing.append("Native rack conditional acceptance")
    if 'actualRack==expectRack && actualPrismatic==expectRack' not in fixture:
        missing.append("Native rack and joint runtime evidence")
    for scope, corners in SCOPES.items():
        if f'case "{scope}"' not in fixture:
            # The four native partition cases are in the same actual MATLAB
            # source switch, avoiding a drift between plan and inventory.
            missing.append("Native fixture scope: " + scope)
    return missing


def report():
    return {
        "scope": "NATIVE_GENERATOR_STATIC_TOPOLOGY_NO_MATLAB_EXECUTION",
        "assumptions": "6 moving corner bodies, 9 joints, 2 axis transforms and 3 probes per corner",
        "cases": {
            name: {
                "corners": list(value.corners),
                "steering_rack": value.steering_rack,
                "moving_bodies": value.moving_bodies,
                "joints": value.joints,
                "rigid_transforms": value.rigid_transforms,
                "probe_transforms": value.probe_transforms,
                "model_components": value.model_components,
            }
            for name in SCOPES
            for value in (expected(name),)
        },
        "source_contract": "PASS" if not source_contract() else "FAIL",
        "missing": source_contract(),
        "performance_claim": "No measured memory or runtime speedup",
    }


if __name__ == "__main__":
    import json
    result = report()
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["source_contract"] == "PASS" else 2)
