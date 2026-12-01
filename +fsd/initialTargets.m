function result = initialTargets(model,omega,rotorOmega)
% Capture the active target configuration after mask evaluation for this start.
path=model+"/Native_Driveline/";
blocks=["Rotor_Inertia";"Carrier_Inertia";"RL_Sun_Inertia";"RR_Sun_Inertia"; ...
    "RL_Wheel_Inertia";"RR_Wheel_Inertia";"RL_Shaft_Spring";"RR_Shaft_Spring"];
variable=[repmat("w",6,1);"phi";"phi"];
enabled=false(8,1);
priority=repmat("Inactive",8,1);
target=nan(8,1);
for i=1:numel(blocks)
    name=char(variable(i));
    block=path+blocks(i);
    enabled(i)=strcmp(get_param(block,[name '_specify']),'on');
    if enabled(i)
        priority(i)=string(get_param(block,[name '_priority']));
        expr=string(get_param(block,name));
        if expr=="RearInitialOmega"
            target(i)=omega;
        elseif expr=="RotorInitialOmega"
            if nargin<3
                rotorOmega=evalin(get_param(model,'ModelWorkspace'),'RotorInitialOmega');
            end
            target(i)=rotorOmega;
        else
            target(i)=str2double(expr);
        end
        assert(isfinite(target(i)),'Unresolved initial target %s in %s.',expr,block);
    end
end
unit=[repmat("rad/s",6,1);"rad";"rad"];
result=table(blocks,variable,unit,enabled,priority,target, ...
    'VariableNames',{'Block','Variable','Unit','Enabled','Priority','Target'});
end
