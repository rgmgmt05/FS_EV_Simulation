function verify_full_wrench_bookkeeping(folder)
% Analytic torque/force boundary check for the Full hub/chassis interface.
% Does not require Full SLX generation or a vehicle transient.
% See docs/full-wrench-power-audit.md for energy limitations of the filters.
arguments
    folder (1,1) string
end
if ~isfolder(folder), mkdir(folder); end
report=table('Size',[0 4], ...
    'VariableTypes',{'double','double','double','double'}, ...
    'VariableNames',{'Case','ForceError_N','MomentError_Nm','NegativeControlError_Nm'});
for k=1:8
    hubs=zeros(18,4);
    contact=zeros(24,1);
    brakes=[2.3;7.1;5.2;4.6]+0.05*k;
    shaft=[3.4;-6.7]+k/9;
    for i=1:4
        axis=[sin(0.41*i+0.09*k);cos(0.37*i-0.12*k);sin(0.21*i+0.04*k)];
        axis=axis/norm(axis);
        trial=[0;0;1];
        if abs(dot(axis,trial))>0.9, trial=[1;0;0]; end
        x=cross(axis,trial); x=x/norm(x);
        z=cross(x,axis);
        R=[x axis z];
        assert(abs(det(R)-1)<1e-12);
        hubs(7:15,i)=R(:);
        contact(6*i-5:6*i)=[14*i;-3*i;50+2*i;3.2*i;-1.1*i;6.8*i];
    end
    angle=0.09*k;
    Rc=[cos(angle),-sin(angle),0;sin(angle),cos(angle),0;0,0,1];
    chassis=zeros(18,1);
    chassis(7:15)=Rc(:);
    aero=[25;44;8];
    torques=zeros(11,1);
    torques(8:9)=shaft;
    [measuredShaft,drive]=fsd.shaftReaction(torques);
    assert(isequal(measuredShaft,shaft) && isequal(drive,[0;0;shaft]), ...
        'Full shaftReaction incorrectly maps rear axle torques.');
    loads=reshape(fsd.bodyLoads(contact,hubs,brakes,measuredShaft,aero,chassis),6,5);
    reference=reshape(contact,6,4);
    expectedAeroForce=Rc*[aero(1);0;-aero(2)];
    expectedAeroMoment=Rc*[0;aero(3);0];
    forceError=max(abs(loads(1:3,1:4)-reference(1:3,:)),[],'all');
    forceError=max(forceError,max(abs(loads(1:3,5)-expectedAeroForce)));
    wheelMoment=zeros(3,1);
    for i=1:4
        R=reshape(hubs(7:15,i),3,3);
        axis=R(:,2);
        driveInput=0;
        if i>2, driveInput=measuredShaft(i-2); end
        % Native wheel spin: I*omega_dot = T_contact + T_drive - T_brake.
        wheelMoment=wheelMoment+axis*(dot(reference(4:6,i),axis) + ...
            driveInput - brakes(i));
        predictedUpright=reference(4:6,i)-axis*dot(reference(4:6,i),axis)+ ...
            axis*brakes(i);
        assert(norm(loads(4:6,i)-predictedUpright)<1e-10, ...
            'Upright moment has an incorrect axial contact/brake split.');
    end
    expectedTotalMoment=sum(reference(4:6,:),2)+expectedAeroMoment;
    momentError=norm(sum(loads(4:6,:),2)+wheelMoment-expectedTotalMoment);
    % Negative control: artificial duplicate wheel brake reaction must break
    % angular momentum cancellation.
    bad=loads;
    firstAxis=reshape(hubs(7:15,1),3,3);
    bad(4:6,1)=bad(4:6,1)+firstAxis(:,2)*brakes(1);
    negativeError=norm(sum(bad(4:6,:),2)+wheelMoment-expectedTotalMoment);
    assert(forceError<1e-10 && momentError<1e-10, ...
        'Conservative unfiltered Full torque/force split failed.');
    assert(negativeError>1, ...
        'Torque duplication negative control was not detected.');
    report=[report;{k,forceError,momentError,negativeError}]; %#ok<AGROW>
end
writetable(report,fullfile(folder,'full-wrench-bookkeeping.csv'));
fprintf('PASS Full unfiltered force and angular-momentum bookkeeping: %d orientations.\n',height(report));
end
