function result = inventory(model,mechanics)
% Capture block identity and the governing state partition after native build.
blocks=find_system(model,'LookUnderMasks','none','FollowLinks','off','Type','Block');
mask=string(get_param(blocks,'MaskType'));
reference=string(get_param(blocks,'ReferenceBlock'));
kind=string(get_param(blocks,'BlockType'));
result=table(string(blocks),kind,mask,reference, ...
    'VariableNames',{'Path','BlockType','MaskType','LibraryReference'});
base=model+"/";
assert(nnz(result.Path==base+"Integrated_States")==1,'Expected one explicit state integrator.');
assert(nnz(mask=="6-DOF Joint" | result.Path==base+"Chassis_6DOF")==double(mechanics=="Full"), ...
    'Unexpected native chassis owner.');
assert(~any(contains(result.Path,["/Mechanical_LSD","/Left_Right_Halfshafts","/State_Derivatives"])), ...
    'A reduced rotational state owner remains in the native model.');
for key=["Motor_Torque_Source","Reduction_Gear","Chain_Sprockets"]
    assert(nnz(result.Path==base+"Native_Driveline/"+key)==1,'Missing or duplicated drivetrain block %s.',key);
end
assert(nnz(endsWith(result.Path,"_Wheel_Inertia"))==2,'Expected two native rear wheel inertias.');
if mechanics=="Full"
    for key=["_Lower_Wishbone","_Upper_Wishbone","_Rocker","_Upright","_Spring_Damper","_Contact_Wrench"]
        assert(nnz(endsWith(result.Path,key))==4,'Four native corners required for %s.',key);
    end
    assert(~any(result.Path==base+["Body_Dynamics","Wheel_Dynamics","Suspension"],'all'), ...
        'Reduced body, wheel translation, or spring force remains active.');
end
end
