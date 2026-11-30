"""Independent Full front-spring stiffness/preload counterfactual.

The existing generator multiplies front stiffness by SpringScale but leaves
natural length unchanged. Therefore the preload changes together with
stiffness. Compute a preload-matched alternative from pinned K&C reference
and hardpoints, without running MATLAB or changing the approved model.
"""

import argparse
import csv
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PARAMETERS = ROOT / "config/parameters.csv"
HARDPOINTS = ROOT / "config/hardpoints.csv"
KNC = ROOT / "tests/fixtures/synthetic/knc.csv"
DEFAULT_SCALES = (0.75, 1.0, 1.25)


def load_parameters(path=PARAMETERS):
    with Path(path).open(newline="", encoding="utf-8-sig") as src:
        p = {row["name"]: float(row["value"]) for row in csv.DictReader(src)}
    keys = ("mass", "muF", "muR", "g", "a", "b", "springF")
    if any(not math.isfinite(p[k]) for k in keys):
        raise ValueError("Nonfinite Full spring parameter")
    if p["a"] <= 0 or p["b"] <= 0 or p["springF"] <= 0 or p["g"] <= 0 or p["mass"] <= 2*(p["muF"]+p["muR"]):
        raise ValueError("Invalid nominal sprung mass or spring geometry")
    return p


def load_front_length(path=HARDPOINTS):
    with Path(path).open(newline="", encoding="utf-8-sig") as src:
        points = {
            (row["axle"], row["point"]):
            tuple(float(row[k]) for k in ("x_m", "y_m", "z_m"))
            for row in csv.DictReader(src)
        }
    a=points["Front", "shock_fixed"]
    b=points["Front", "rocker_shock"]
    length=math.sqrt(sum((x-y)**2 for x,y in zip(a,b)))
    if not math.isfinite(length) or length<=0:
        raise ValueError("Invalid spring nominal length")
    return length


def load_front_ratio(path=KNC):
    with Path(path).open(newline="", encoding="utf-8-sig") as src:
        points={round(float(row["Bump_m"]), 6): float(row["DamperTravel_m"])
                for row in csv.DictReader(src) if row["Axle"]=="Front"}
    delta=0.0025
    ratio=(points[delta]-points[-delta])/(2*delta)
    if not math.isfinite(ratio) or ratio<=0:
        raise ValueError("Invalid Full front K&C motion ratio")
    return ratio


def compare(p, spring_length, motion_ratio, scales=DEFAULT_SCALES):
    if not math.isfinite(spring_length) or spring_length<=0 or not math.isfinite(motion_ratio) or motion_ratio<=0:
        raise ValueError("Invalid nominal spring length or motion ratio")
    sprung=p["mass"]-2*(p["muF"]+p["muR"])
    front_force=sprung*p["g"]*p["b"]/(2*(p["a"]+p["b"]))
    preload=front_force/motion_ratio
    extension=preload/p["springF"]
    values=[]
    for scale in scales:
        if not math.isfinite(scale) or scale<=0:
            raise ValueError("SpringScale must be finite and positive")
        old_natural=spring_length+extension
        compensated_natural=spring_length+extension/scale
        fixed_preload=p["springF"]*scale*(old_natural-spring_length)
        compensated_preload=p["springF"]*scale*(compensated_natural-spring_length)
        values.append({
            "spring_scale": scale,
            "stiffness_N_per_m": p["springF"]*scale,
            "fixed_natural_length_m": old_natural,
            "preload_matched_natural_length_m": compensated_natural,
            "fixed_length_static_force_N": fixed_preload,
            "preload_matched_static_force_N": compensated_preload,
            "fixed_length_preload_error_N": fixed_preload-preload,
            "preload_matched_error_N": compensated_preload-preload,
            "incremental_axial_stiffness_N_per_m": p["springF"]*scale,
        })
    return {
        "scope": "ARCHIVED_KNC_SPRING_ORACLE_NO_MATLAB_RUN",
        "front_motion_ratio_approx": motion_ratio,
        "front_sprung_support_N": front_force,
        "front_spring_preload_N": preload,
        "nominal_length_m": spring_length,
        "nominal_natural_extension_m": extension,
        "cases": values,
    }


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parameters",type=Path,default=PARAMETERS)
    parser.add_argument("--hardpoints",type=Path,default=HARDPOINTS)
    parser.add_argument("--knc",type=Path,default=KNC)
    parser.add_argument("--output",type=Path)
    args=parser.parse_args()
    report=compare(load_parameters(args.parameters),load_front_length(args.hardpoints),
                   load_front_ratio(args.knc))
    payload=json.dumps(report,indent=2,allow_nan=False)+"\n"
    if args.output: args.output.write_text(payload,encoding="utf-8")
    print(payload,end="")
    return 0


if __name__=="__main__":
    raise SystemExit(main())
