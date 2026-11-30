function loads = bodyLoads(contact,hubs,brake,shaft,aero,chassis)
% Resolve actuator and contact wrenches at the four hubs and the chassis CG.
frames=reshape(hubs,18,4);
wrench=reshape(contact,6,4);
bodyRotation=reshape(chassis(7:15),3,3);
chassisForce=bodyRotation*[aero(1);0;-aero(2)];
chassisMoment=bodyRotation*[0;aero(3);0];
for i=1:4
    axis=frames(10:12,i);
    moment=wrench(4:6,i);
    % Axial contact torque acts on the wheel spin inertia. The upright
    % receives its transverse component and the opposite brake torque.
    wrench(4:6,i)=moment-axis*dot(moment,axis)+axis*brake(i);
    if i>2
        % Rear shaft torque enters the wheel at the other side of this pair.
        chassisMoment=chassisMoment-axis*shaft(i-2);
    end
end
loads=[wrench(:);chassisForce;chassisMoment];
end
