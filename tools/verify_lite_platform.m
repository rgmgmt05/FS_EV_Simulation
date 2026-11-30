function verify_lite_platform(folder,base)
% Bump design sensitivity, refined histories and independent wheel balances.
% Thresholds apply to the synthetic Baseline fixture only.
if nargin<2, base=fs_config("Baseline","Bump"); end
options=struct('Duration',2,'SampleEvery',1);
c=base;
c.profile='Baseline'; c.scenario='Bump';
r=fsd.liteRun(c,options);
% One quarter turn maps body-forward tire force to world +Y.
fixture=r; fixture.states(1,4:6)=[0 0 pi/2]; fixture.tires(1,1:12)=0;
fixture.tires(1,1)=100;
pose=fsd.liteReplayPose(fixture,c.p,1);
assert(norm(pose.force(1,:)-[0 100 0])<1e-10 && ...
    abs(pose.contact(1,2)-r.states(1,2)-c.p.a)<1e-10, ...
    'Replay yaw transform changed force or FL position');
options.Step=c.step/2;
fine=fsd.liteRun(c,options);
options.Step=c.step/4;
finest=fsd.liteRun(c,options);
channels=[4 12 21:25 30:32];
low=interp1(r.time,r.states(:,channels),finest.time);
medium=interp1(fine.time,fine.states(:,channels),finest.time);
coarseError=max(abs(low-finest.states(:,channels)));
fineError=max(abs(medium-finest.states(:,channels)));
assert(all(fineError<=1.1*coarseError+1e-8),'Refinement increased history error');
fid=fopen(fullfile(folder,'refinement.csv'),'w'); assert(fid>=0);
fprintf(fid,'StateIndex,CoarseMaxError,MediumMaxError\n');
fprintf(fid,'%d,%.12g,%.12g\n',[channels;coarseError;fineError]); fclose(fid);
balance=fsd.liteWheelBalance(finest,c.p);
driveline=fsd.liteDrivelineBalance(finest,c.p);
assert(driveline.maxAbsWork<5 && driveline.maxAbsMomentum<0.1 && ...
    min(driveline.clutchLoss)>=-1e-9,'Chain-to-wheel balance outside budget');
bad=finest; bad.chain(:,1)=-bad.chain(:,1);
reversed=fsd.liteDrivelineBalance(bad,c.p);
assert(reversed.maxAbsWork>5 || reversed.maxAbsMomentum>0.1, ...
    'Wrong chain torque sign passed energy and momentum checks');
assert(balance.frontDrivePeak<1e-12 && max(balance.peakImpulse)<0.1 && ...
    max(balance.peakWork)<5,'Wheel momentum or kinetic-energy residual exceeded budget');
bad=finest; bad.shaftTorques=-bad.shaftTorques;
control=fsd.liteWheelBalance(bad,c.p);
assert(max(control.peakImpulse)>0.1 || max(control.peakWork)>5,'Reversed shaft passed');
bad=finest; bad.driveTorques(:,1)=1;
control=fsd.liteWheelBalance(bad,c.p);
assert(control.frontDrivePeak>1e-12,'Front drive negative control passed');
modified=c; modified.p.springF=1.2*c.p.springF;
if isfield(modified,'parameters')
    row=modified.parameters.name=="springF";
    modified.parameters.value(row)=modified.p.springF;
    modified.parameters.basis(row)="Design study override";
    modified.parameters.status(row)="provisional";
end
stiff=fsd.liteRun(modified,options);
assert(max(abs(stiff.tires(:,9)-finest.tires(:,9)))>1 && ...
    max(abs(stiff.states(:,4)-finest.states(:,4)))>1e-6,'No spring sensitivity');
save(fullfile(folder,'bump-design-comparison.mat'),'r','c','fine','finest','stiff', ...
    'modified','balance','driveline','-v7');
saveReplay(fullfile(folder,'replay-baseline.mat'),finest,c);
saveReplay(fullfile(folder,'replay-stiff.mat'),stiff,modified);
fprintf('PASS wheel impulse/work, negative controls, refinement and spring response.\n');
end

function saveReplay(file,r,c)
% Thin every time-aligned channel to ~100 Hz. Keep both end samples.
count=numel(r.time);
stride=max(1,round(.01/median(diff(r.time))));
samples=unique([1:stride:count,count]);
fields=fieldnames(r);
for i=1:numel(fields)
    field=fields{i};
    if isnumeric(r.(field)) && size(r.(field),1)==count
        r.(field)=r.(field)(samples,:);
    end
end
save(file,'r','c','-v7');
end
