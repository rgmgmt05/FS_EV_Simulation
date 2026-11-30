"""Independent vehicle static normal-load and moment-balance oracle.

The values come from config/parameters.csv, not from nativeTires or the
Multibody solver. This is a physical acceptance target for the guarded
MATLAB fixture, not new simulation evidence.
"""
import argparse
import csv
import json
import math
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
PARAMETERS=ROOT/"config/parameters.csv"
CORNERS=("FL","FR","RL","RR")


def read_parameters(path=PARAMETERS):
    with Path(path).open(encoding="utf-8-sig",newline="") as stream:
        p={row["name"]:float(row["value"]) for row in csv.DictReader(stream)}
    for key in ("mass","g","a","b","trackF","trackR","tireK","radius","muF","muR"):
        if not math.isfinite(p[key]) or p[key]<=0:
            raise ValueError(f"Invalid vehicle parameter: {key}")
    if p["mass"]<=2*(p["muF"]+p["muR"]):
        raise ValueError("Total mass must exceed the four unsprung masses")
    return p


def equilibrium(p, yaw=0.0, missing=(), ground_bumps=None, heave=0.0):
    if ground_bumps is None:
        ground_bumps=[0.0]*4
    if len(ground_bumps)!=4 or not math.isfinite(yaw) or not math.isfinite(heave):
        raise ValueError("Invalid static contact request")
    if any(not math.isfinite(v) for v in ground_bumps):
        raise ValueError("Nonfinite road elevation")
    if any(i not in CORNERS for i in missing):
        raise ValueError("Unknown wheel")
    wheelbase=p["a"]+p["b"]
    weight=p["mass"]*p["g"]
    # Same independently derived nominal axle support as the Full generator:
    # corner unsprung gravity + sprung gravity with CG lever arms.
    sprung=p["mass"]-2*(p["muF"]+p["muR"])
    front=p["muF"]*p["g"]+sprung*p["g"]*p["b"]/(2*wheelbase)
    rear=p["muR"]*p["g"]+sprung*p["g"]*p["a"]/(2*wheelbase)
    normal=[front,front,rear,rear]
    initial_pen=[fz/p["tireK"] for fz in normal]
    x=[p["a"],p["a"],-p["b"],-p["b"]]
    y=[p["trackF"]/2,-p["trackF"]/2,p["trackR"]/2,-p["trackR"]/2]
    c,s=math.cos(yaw),math.sin(yaw)
    measured=[]
    horizontal_moment=[0.0,0.0,0.0]
    approximate_unsprung_gravity_moment=[0.0,0.0,0.0]
    for i,corner in enumerate(CORNERS):
        penetration=initial_pen[i]+ground_bumps[i]-heave
        fz=0.0 if corner in missing else p["tireK"]*max(0.0,penetration)
        measured.append(fz)
        rx=c*x[i]-s*y[i]
        ry=s*x[i]+c*y[i]
        # r x F_world, where F_world=(0,0,Fz)
        horizontal_moment[0]+=ry*fz
        horizontal_moment[1]-=rx*fz
        mass = p["muF"] if i<2 else p["muR"]
        approximate_unsprung_gravity_moment[0]-=ry*mass*p["g"]
        approximate_unsprung_gravity_moment[1]+=rx*mass*p["g"]
    load=sum(measured)
    return {
        "initial_normal_N":dict(zip(CORNERS,normal)),
        "initial_penetration_m":dict(zip(CORNERS,initial_pen)),
        "result_normal_N":dict(zip(CORNERS,measured)),
        "weight_N":weight,
        "vertical_force_residual_N":load-weight,
        "cg_moment_residual_Nm":[v+w for v,w in zip(
            horizontal_moment,approximate_unsprung_gravity_moment)],
        "raw_contact_moment_about_cg_Nm":horizontal_moment,
        "approximate_unsprung_gravity_moment_Nm":approximate_unsprung_gravity_moment,
        "yaw_rad":yaw,
    }


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parameters",type=Path,default=PARAMETERS)
    parser.add_argument("--output",type=Path)
    args=parser.parse_args()
    p=read_parameters(args.parameters)
    report=equilibrium(p)
    fx=abs(report["vertical_force_residual_N"])
    mx=max(abs(v) for v in report["cg_moment_residual_Nm"])
    report.update(status="OFFLINE_PASS" if fx<1e-9 and mx<1e-9 else "FAIL",
                  scope="INDEPENDENT_STATIC_ACCEPTANCE_TARGET_NOT_MATLAB")
    data=json.dumps(report,indent=2,allow_nan=False)+"\n"
    if args.output:args.output.write_text(data,encoding="utf-8")
    print(data,end="")
    return 0 if report["status"]=="OFFLINE_PASS" else 2


if __name__=="__main__":
    raise SystemExit(main())
