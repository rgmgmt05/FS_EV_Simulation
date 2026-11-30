"""Source-contract audit of the Full contact/suspension/chassis feedback path.

This identifies disconnected or duplicated signal/state ownership in the
checked-in generator. It does NOT inspect a compiled SLX or simulate dynamics.
Reports missing contracts individually and rejects deliberately damaged source.
"""

import argparse
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
SOURCES = (
    "fs_build_detailed.m",
    "+fsd/multibody.m",
    "+fsd/multibodySignals.m",
    "+fsd/nativeTires.m",
    "+fsd/bodyLoads.m",
    "+fsd/stateMultibody.m",
    "+fsd/frontSpin.m",
)

# The dynamic link and mechanical frame wiring is specified in generator
# code; the strict list below intentionally fails closed after a refactor,
# so it can be reviewed and updated with physical-graph evidence.
CONTRACTS = {
    "full_architecture": {
        "fs_build_detailed.m": [
            'if full\n    fsd.multibody(model,c);',
            'defs=[defs;suspensionDefs];',
            'rates=["Front_Spin/1","Battery/1"]',
            'fsd.line(model,"Rates/1","Integrated_States/1")',
        ],
        "+fsd/multibody.m": [
            'joint(mb,"Chassis_6DOF",SixDofJoint,"World/W","Chassis/CG")',
            'emitDiagramPorts=model~=""',
            'if emitDiagramPorts\n    probe(mb,"Chassis_Probe","Chassis/CG")',
            'for i=active',
            'addCorner(mb,corners(i),points{i},unsprung,p.rigSolidSize,tieBase,c.native,emitDiagramPorts)',
        ],
    },
    "motion_observation": {
        "+fsd/multibodySignals.m": [
            'motionPacket("Chassis",model+"/Chassis_Probe",true)',
            'packet=motionPacket(tag,hub,false)',
            'fsd.line(model,packet,"Native_Hubs/"+i)',
            'physical(world,"W",sensor,"B")',
            'physical(follower,"F",sensor,"F")',
        ],
        "+fsd/stateMultibody.m": [
            'R=reshape(chassis(7:15),3,3)',
            "R.'*chassis(4:6)",
            "R.'*chassis(16:18)",
            "poses(3,:).'-p.radius",
            'z(1:2);w(6:7);z(3:8);w(4:5);w(8:9)',
        ],
    },
    "tire_body_feedback": {
        "+fsd/nativeTires.m": [
            'tr=tires(virtual,k,s,d,cfg,p,tireMap)',
            'k(i,3)=-gap',
            'if k(i,3)<=0',
            'tr(i,1:4)=0',
            'moment=cross(offsets(:,i),force)+rolling*axes(:,i)',
        ],
        "+fsd/multibodySignals.m": [
            'links(end+1,:)=["Body_Loads/1","Body_Load_Channels/1"]',
            'links(end+1,:)=["Body_Load_Channels/"+channel,filter+"/1"]',
            'fsd.line(model,filter+"/1",split+"/1")',
            'fsd.line(model,split+"/1",tag+"_N/1")',
            'fsd.line(model,split+"/2",tag+"_Nm/1")',
            'physical(frame,"F",wrench,"F")',
            'physical(f,one(f),wrench,"f")',
            'physical(m,one(m),wrench,"t")',
            'attachWrench(tag+"_Contact_Wrench",hub,i,nominalContact(i))',
            'attachWrench("Chassis_Wrench",model+"/Chassis_Probe",5,0)',
        ],
        "+fsd/bodyLoads.m": [
            'wrench=reshape(contact,6,4)',
            'wrench(4:6,i)=moment-axis*dot(moment,axis)+axis*brake(i)',
            'chassisMoment=chassisMoment-axis*shaft(i-2)',
            'loads=[wrench(:);chassisForce;chassisMoment]',
        ],
    },
    "physical_suspension": {
        "+fsd/multibodySignals.m": [
            'spring=block(springSource,tag+"_Spring_Damper"',
            'physical(anchor,"F",spring,"B")',
            'physical(damper,"F",spring,"F")',
            'physical(anchor,"F",measure,"B")',
            'physical(damper,"F",measure,"F")',
        ],
        "+fsd/multibody.m": [
            'joint(mb,tag+"_Lower_Hinge",RevoluteJoint',
            'joint(mb,tag+"_Upper_Hinge",RevoluteJoint',
            'joint(mb,tag+"_Lower_Ball",SphericalJoint',
            'joint(mb,tag+"_Upper_Ball",SphericalJoint',
            'rod(mb,tag+"_Tie_Rod"',
            'rod(mb,tag+"_Pushrod"',
            'if emitDiagramPorts\n    probe(mb,tag+"_Hub_Probe"',
            'probe(mb,tag+"_Spring_Anchor"',
            'probe(mb,tag+"_Damper_Probe"',
        ],
    },
    "front_spin_single_owner": {
        "+fsd/frontSpin.m": [
            'rate=(tr(1:2,4)-br(1:2))/p.wheelJ',
        ],
        "fs_build_detailed.m": [
            'rates=["Front_Spin/1","Battery/1"]',
            'initial="ElectricalInitial"',
            "numRates='2'",
        ],
    },
}

# Block sources are checked as ordered input contracts, not merely the
# presence of matching names elsewhere in comments.
REQUIRED_CHARTS = {
    "State_Assembly": ('stateMultibody', ['"Integrated_States"', '"Native_Driveline/1"', 'bodyPacket', '"Native_Hubs"', '"P"']),
    "Tires": ('nativeTires', ['"State_Assembly"', '"Native_Hubs"', '"Driver"', '"Cfg"', '"P"', '"TireMap"']),
    "Body_Loads": ('bodyLoads', ['"Tires/3"', '"Native_Hubs"', '"Brakes"', '"Shaft_Reaction/1"', '"Aero"', 'bodyPacket']),
    "Front_Spin": ('frontSpin', ['"Tires"', '"Brakes"', '"P"']),
    "Spring_Observation": ('springObservation', ['"Native_Springs"', '"Spring_Nominal"', '"Tires/2"']),
}

def squeeze(source):
    # Reformatting whitespace alone may not break the physical contract.
    return re.sub(r'\s+', '', '\n'.join(
        line for line in source.splitlines()
        if not line.lstrip().startswith('%')
    ))


def check_sources(texts):
    missing = []
    normalized = {path: squeeze(text) for path, text in texts.items()}
    results = {}
    for section, by_file in CONTRACTS.items():
        faults = []
        for path, needles in by_file.items():
            for needle in needles:
                if squeeze(needle) not in normalized[path]:
                    faults.append(f'{path}: {needle}')
        results[section] = "PASS_STATIC" if not faults else "FAIL_STATIC"
        missing.extend(faults)

    source = texts["+fsd/multibodySignals.m"]
    for name, (implementation, arguments) in REQUIRED_CHARTS.items():
        rx = (r'"' + re.escape(name) + r'"\s*,\s*"' +
              re.escape(implementation) + r'"\s*,\s*native\s*,\s*\[([^\]]+)\]')
        match = re.search(rx, source)
        if match is None:
            missing.append(f"+fsd/multibodySignals.m: missing chart or wrong function: {name}/{implementation}")
            continue
        body = squeeze(match.group(1))
        expected = [squeeze(a) for a in arguments]
        actual = re.findall(r'"[^"]+"|[a-zA-Z_][a-zA-Z0-9_]*', body)
        if actual != expected:
            missing.append(f"+fsd/multibodySignals.m: incorrect ordered inputs {name}: {actual}")

    # The physical graph must have exactly one writable generator for each
    # contact wrench channel, and Full must assemble all 4 corners.
    mb = normalized["+fsd/multibody.m"]
    full = normalized["fs_build_detailed.m"]
    sig = normalized["+fsd/multibodySignals.m"]
    for token, count in [
        ('attachWrench(tag+"_Contact_Wrench",hub,i,nominalContact(i))', 1),
        ('fori=1:4', 1),
    ]:
        if sig.count(squeeze(token)) != count:
            missing.append(f"+fsd/multibodySignals.m: unexpected count of {token}")
    if mb.count('corners=["FL","FR","RL","RR"]') != 1:
        missing.append("+fsd/multibody.m: missing or duplicated four-corner inventory")
    if full.count('rates=["Front_Spin/1","Battery/1"]') != 1:
        missing.append("fs_build_detailed.m: Full rates duplicate or missing")
    return {
        "status": "OFFLINE_PASS" if not missing else "FAIL",
        "scope": "GENERATOR_SOURCE_CONTRACT_NO_COMPILED_SLX",
        "checks": results,
        "chart_checks": sorted(REQUIRED_CHARTS),
        "faults": missing,
        "matlab": "NOT_RUN",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    texts = {file: (args.root / file).read_text(encoding="utf-8-sig") for file in SOURCES}
    report = check_sources(texts)
    data = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(data, encoding="utf-8")
    print(data, end="")
    return 0 if report["status"] == "OFFLINE_PASS" else 2

if __name__ == "__main__":
    raise SystemExit(main())
