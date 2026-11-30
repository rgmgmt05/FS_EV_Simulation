"""Check archived Full signal cycles and nominal suspension constraint rank offline."""

from pathlib import Path
from zipfile import ZipFile
from xml.etree import ElementTree as ET
from collections import deque
import csv
import hashlib
import json
import math
import argparse

root_dir = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("model", type=Path, help="Generated Full SLX")
parser.add_argument("--knc-model", type=Path, help="Optional generated front K&C SLX")
parser.add_argument("--prior-geometry", type=Path, help="Optional comparison SLX")
args = parser.parse_args()
model = args.model

def fields(node):
    return {p.attrib["Name"]: p.text for p in node.findall("P")}

def config(path, keys):
    with ZipFile(path) as archive:
        xml = ET.fromstring(archive.read("simulink/configSet0.xml"))
    return {p.attrib["Name"]:p.text for p in xml.iter("P") if p.attrib["Name"] in keys}

def cycle_nodes(names, edges):
    outgoing={n:set() for n in names}
    indegree=dict.fromkeys(names,0)
    for a,b in edges:
        if b not in outgoing[a]:
            outgoing[a].add(b)
            indegree[b]+=1
    ready=deque(n for n in names if indegree[n]==0)
    while ready:
        for n in outgoing[ready.popleft()]:
            indegree[n]-=1
            if indegree[n]==0: ready.append(n)
    return sorted(n for n,degree in indegree.items() if degree)

with ZipFile(model) as archive:
    assert archive.testzip() is None
    root=ET.fromstring(archive.read("simulink/systems/system_root.xml"))
blocks={b.attrib["SID"]:(b.attrib["Name"],b.attrib["BlockType"],fields(b)) for b in root.findall("Block")}
chassis=fields(root.find("Block[@Name='Chassis_6DOF']/InstanceData"))
with (root_dir / "config/parameters.csv").open(newline="",encoding="utf-8") as file:
    nominal={row["name"]:float(row["value"]) for row in csv.DictReader(file)
             if row["name"] in {"h","mass","g","tireK"}}
nominal_height=nominal["h"]-nominal["mass"]*nominal["g"]/(4*nominal["tireK"])
chassis_target={
    "artifact_block": "Chassis_6DOF",
    "vertical_enabled": chassis["PzPositionTargetSpecify"]=="on",
    "vertical_value": float(chassis["PzPositionTargetValue"]),
    "vertical_units": chassis["PzPositionTargetValueUnits"],
    "expected_height_m_from_nominal_inputs": nominal_height,
    "longitudinal_velocity_enabled": chassis["PxVelocityTargetSpecify"]=="on",
    "longitudinal_velocity_value": chassis["PxVelocityTargetValue"],
}
signals=set()
for line in root.findall("Line"):
    if line.attrib.get("LineType")=="Connection": continue
    src=fields(line).get("Src")
    if not src or "#out:" not in src: continue
    for p in line.iter("P"):
        if p.attrib["Name"]=="Dst" and p.text and "#in:" in p.text:
            signals.add((blocks[src.split("#")[0]][0],blocks[p.text.split("#")[0]][0]))
inputs=[name for name,_,par in blocks.values() if "Simulink-PS" in (par.get("SourceBlock") or "")]
outputs=[name for name,_,par in blocks.values() if "PS-Simulink" in (par.get("SourceBlock") or "")]
memory={n for n,k,p in blocks.values() if k=="Integrator" or (k=="StateSpace" and p.get("D")=="zeros(6)") or (k=="TransferFcn" and p.get("Numerator","[1]") in ("[1]","1") and p.get("Denominator")=="[ShaftInputFilter 1]")}
names={x[0] for x in blocks.values()}|{"<native Multibody>"}
conservative=signals|{(n,"<native Multibody>") for n in inputs}|{("<native Multibody>",n) for n in outputs}
# All other top-level blocks, including the drivetrain subsystem, are treated as feedthrough.
reduced={(a,b) for a,b in conservative if b not in memory}
unresolved=cycle_nodes(names,reduced)
assert len(memory)==9 and len(inputs)==11 and len(outputs)==34, (memory,inputs,outputs)
assert not unresolved, unresolved
assert cycle_nodes(names,conservative), "Removing the filter cuts must reveal feedback"

def sub(a,b): return tuple(x-y for x,y in zip(a,b))
def dot(a,b): return sum(x*y for x,y in zip(a,b))
def cross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def normal(a):
    scale=math.sqrt(dot(a,a))
    return tuple(x/scale for x in a)
basis=((1,0,0),(0,1,0),(0,0,1))
def perpendicular(axis):
    first=normal(cross(axis,min(basis,key=lambda b:abs(dot(axis,b)))))
    return (first,cross(axis,first))

with (root_dir / "config/hardpoints.csv").open(newline="",encoding="utf-8") as file:
    points={(r["axle"],r["point"]):tuple(float(r[n]) for n in ("x_m","y_m","z_m")) for r in csv.DictReader(file)}

def corner(axle,side):
    h={n:(a,side*b,c) for (ax,n),(a,b,c) in points.items() if ax==axle}
    origins=[h[n] for n in ("lower_front","upper_front","hub","rocker_pivot","tierod_inner","pushrod_lower")]
    rows=[]
    def add(a,b,p,angular):
        for axis in basis:
            row=[0.0]*36
            for body,sign in ((a,-1),(b,1)):
                if body is not None:
                    i=body*6
                    row[i:i+6]=[sign*x for x in (*axis,*cross(sub(p,origins[body]),axis))]
            rows.append(row)
        for axis in angular:
            row=[0.0]*36
            for body,sign in ((a,-1),(b,1)):
                if body is not None:
                    i=body*6+3
                    row[i:i+3]=[sign*x for x in axis]
            rows.append(row)
    for name,i in (("lower",0),("upper",1)):
        add(None,i,h[name+"_front"],perpendicular(normal(sub(h[name+"_front"],h[name+"_rear"]))))
        add(i,2,h[name+"_ball"],())
    add(None,3,h["rocker_pivot"],perpendicular(basis[0]))
    for b1,b2,index,a,b in ((None,2,4,"tierod_inner","tierod_outer"),(0,3,5,"pushrod_lower","rocker_push")):
        add(b1,index,h[a],(normal(sub(h[b],h[a])),))
        add(index,b2,h[b],())
    return rows

def rank(rows, tol=1e-10):
    rows=[r[:] for r in rows]
    k=0
    pivots=[]
    for i in range(len(rows[0])):
        if k==len(rows): break
        m=max(range(k,len(rows)),key=lambda p:abs(rows[p][i]))
        p=rows[m][i]
        if abs(p)<=tol: continue
        pivots.append(abs(p))
        rows[k],rows[m]=rows[m],rows[k]
        for j in range(k+1,len(rows)):
            scale=rows[j][i]/p
            for q in range(i,len(rows[j])):
                rows[j][q]-=scale*rows[k][q]
        k+=1
    return k,min(pivots,default=0)

kinematics={}
for name,axle,side in (("FL","Front",1),("FR","Front",-1),("RL","Rear",1),("RR","Rear",-1)):
    rows=corner(axle,side)
    count,pivot=rank(rows)
    kinematics[name]={"twist_columns":36,"constraint_rows":len(rows),"rank":count,"minimum_elimination_pivot":pivot,"rank_after_removing_one_constraint":rank(rows[:-1])[0]}
    assert len(rows)==count==35 and kinematics[name]["rank_after_removing_one_constraint"]==34

cfg=("SolverName","SolverJacobianMethodControl","AlgebraicLoopSolver","SimCompilerOptimization","BuildConfiguration","SimscapeCompileComponentReuse","SimscapeMultithreadedCompilation","SimscapeCacheCompileArtifacts","SimscapeCompileArtifactsDiskCache","SimMechanicsOpenEditorOnUpdate","SimscapeLogType")
data={
    "archived_full_sha256":hashlib.sha256(model.read_bytes()).hexdigest(),
    "archived_chassis_target":chassis_target,
    "full_configuration":config(model,cfg),
    "prior_geometry_configuration":config(args.prior_geometry,cfg) if args.prior_geometry else None,
    "prior_front_knc_configuration":config(args.knc_model,cfg) if args.knc_model else None,
    "full_root_signal_edges":len(signals),"multibody_inputs_conservatively_connected":len(inputs),
    "multibody_outputs_conservatively_connected":len(outputs),"strictly_proper_blocks":sorted(memory),
    "remaining_cycles_after_state_cuts":unresolved,
    "nominal_fixed_chassis_fixed_rack_corner_jacobian":kinematics,
}
print(json.dumps(data,indent=2))
