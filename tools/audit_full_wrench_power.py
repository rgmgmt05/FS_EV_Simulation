"""Quantify requested-vs-applied Full Multibody wrench port-power mismatch.

Input is an exported Full time-history CSV. This utility cannot generate a
MATLAB history and cannot prove Full simulation correctness by itself.
All force/moment and frame velocity vectors are in world coordinates.

Required column convention (zero-indexed):
  time_s
  requested_0 ... requested_29
  applied_0 ... applied_29
  hub_0 ... hub_71 (four consecutive 18-state motion packets)
  chassis_0 ... chassis_17 (18-state motion packet)

Each 18-packet is [position3, velocity3, rotation9, angular_velocity3];
each six-wrench is [force3, moment3]. Port order: FL,FR,RL,RR,chassis.
"""

import argparse
import csv
import json
import math
from pathlib import Path


def _dot(first, second):
    return sum(a*b for a,b in zip(first,second))


def _v(values, prefix, count):
    return [float(values[f"{prefix}_{i}"]) for i in range(count)]


def power_sample(row):
    req = _v(row,"requested",30)
    applied = _v(row,"applied",30)
    hubs = _v(row,"hub",72)
    chassis = _v(row,"chassis",18)
    if not all(map(math.isfinite,req+applied+hubs+chassis)):
        raise ValueError("Nonfinite Full state or wrench value")
    total_requested=0.0
    total_applied=0.0
    per_port=[]
    for i in range(5):
        packet = chassis if i==4 else hubs[18*i:18*(i+1)]
        velocity=packet[3:6]
        omega=packet[15:18]
        a=i*6
        request_power=_dot(req[a:a+3],velocity)+_dot(req[a+3:a+6],omega)
        apply_power=_dot(applied[a:a+3],velocity)+_dot(applied[a+3:a+6],omega)
        per_port.append(apply_power-request_power)
        total_requested+=request_power
        total_applied+=apply_power
    return {"requested_power_W":total_requested,"applied_power_W":total_applied,
            "difference_W":total_applied-total_requested,
            "port_differences_W":per_port}


def audit_file(path, limit_j=None, limit_relative=None):
    with Path(path).open(encoding="utf-8-sig",newline="") as source:
        reader=csv.DictReader(source)
        required={"time_s"}
        for prefix,n in (("requested",30),("applied",30),("hub",72),("chassis",18)):
            required.update(f"{prefix}_{i}" for i in range(n))
        missing=required-set(reader.fieldnames or [])
        if missing:
            raise ValueError(f"Missing {len(missing)} required Full port columns: {sorted(missing)[:6]}")
        previous=None
        start_time=None
        count=0
        signed=absolute=boundary=0.0
        peak=0.0
        port_absolute=[0.0]*5
        for row in reader:
            time=float(row["time_s"])
            if not math.isfinite(time) or (previous and time<=previous[0]):
                raise ValueError("Full sample time must be finite and strictly increasing")
            if start_time is None:
                start_time=time
            sample=power_sample(row)
            peak=max(peak,abs(sample["difference_W"]))
            if previous:
                dt=time-previous[0]
                # Piecewise-linear signed energy and conservative trapezoid
                # absolute integral at the measured sample nodes.
                signed+=0.5*dt*(sample["difference_W"]+previous[1]["difference_W"])
                absolute+=0.5*dt*(abs(sample["difference_W"])+abs(previous[1]["difference_W"]))
                boundary+=0.5*dt*(abs(sample["requested_power_W"])+
                                    abs(previous[1]["requested_power_W"]))
                for j in range(5):
                    port_absolute[j]+=0.5*dt*(abs(sample["port_differences_W"][j])+
                                             abs(previous[1]["port_differences_W"][j]))
            previous=(time,sample)
            count+=1
    if count<2:
        raise ValueError("Full port audit requires at least two samples")
    if limit_j is not None and (not math.isfinite(limit_j) or limit_j<0):
        raise ValueError("Invalid absolute mismatch limit")
    if limit_relative is not None and (not math.isfinite(limit_relative) or limit_relative<0):
        raise ValueError("Invalid relative mismatch limit")
    rel=absolute/boundary if boundary>0 else (0.0 if absolute==0 else None)
    status="ANALYSIS_ONLY"
    if limit_j is not None or limit_relative is not None:
        passes_abs=limit_j is None or absolute<=limit_j
        passes_rel=limit_relative is None or (rel is not None and rel<=limit_relative)
        status="PASS" if passes_abs and passes_rel else "FAIL"
    return {
        "scope":"EXPORTED_FULL_PORT_HISTORY_ONLY",
        "status":status,
        "samples":count,
        "duration_s":time-start_time,
        "peak_net_power_mismatch_W":peak,
        "signed_net_mismatch_energy_J":signed,
        "absolute_net_mismatch_energy_J":absolute,
        "requested_boundary_abs_energy_J":boundary,
        "relative_abs_net_mismatch":rel,
        "per_port_absolute_mismatch_energy_J":dict(zip(
            ("FL","FR","RL","RR","Chassis"),port_absolute)),
        "threshold_absolute_J":limit_j,
        "threshold_relative":limit_relative,
        "matlab_execution":"NOT_PERFORMED_BY_THIS_TOOL",
    }


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv",type=Path)
    parser.add_argument("--limit-j",type=float)
    parser.add_argument("--limit-relative",type=float)
    parser.add_argument("--output",type=Path)
    args=parser.parse_args()
    result=audit_file(args.csv,args.limit_j,args.limit_relative)
    serial=json.dumps(result,indent=2,allow_nan=False)+"\n"
    if args.output:
        args.output.write_text(serial,encoding="utf-8")
    print(serial,end="")
    return 2 if result["status"]=="FAIL" else 0


if __name__=="__main__":
    raise SystemExit(main())
