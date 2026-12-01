function tests = testReducedSimulink()
tests=functiontests(localfunctions);
end

function setupOnce(testCase)
root=fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
testCase.TestData.Root=root;
end

function testBuildRunAndImport(testCase)
model=fs_build("Baseline");
testCase.addTeardown(@() close_system(model,0));
[r,c]=fs_run("Baseline","Acceleration");
m=fs_metrics(r,c);
verifyEqual(testCase,r.time(end),c.duration,'AbsTol',1e-9);
verifyTrue(testCase,all(isfinite(r.states),'all'));
verifyGreaterThan(testCase,m.Acceleration75m_s,4.5);
verifyLessThan(testCase,m.Acceleration75m_s,6.0);
verifyEqual(testCase,r.driveTorques(:,1:2),zeros(numel(r.time),2),'AbsTol',1e-12);
fixture=matlab.unittest.fixtures.TemporaryFolderFixture;
testCase.applyFixture(fixture);
prediction=fullfile(fixture.Folder,'prediction.csv');
fs_holdout_trace(r,prediction);
trace=readtable(prediction);
verifyEqual(testCase,trace.Properties.VariableNames, ...
    {'time_s','x_m','y_m','u_mps','yaw_rate_radps','roll_rad', ...
    'wheel_fl_radps','wheel_fr_radps','wheel_rl_radps','wheel_rr_radps','soc','pack_power_w'});
verifyEqual(testCase,trace{:,:},[r.time,r.states(:,[1 2 7 12 4 21:25]),r.battery(:,4)], ...
    'RelTol',1e-12,'AbsTol',1e-12);
id=fs_sdi_run(r,"Reduced Simulink | 75 m");
testCase.addTeardown(@() Simulink.sdi.deleteRun(id));
run=Simulink.sdi.getRun(id);
verifyEqual(testCase,double(run.SignalCount),10);
end

function testImportLiteReplay(testCase)
d=load(fullfile(testCase.TestData.Root,'examples','bump','replay-baseline.mat'),'r');
id=fs_sdi_run(d.r,"Lite | saved Bump");
testCase.addTeardown(@() Simulink.sdi.deleteRun(id));
run=Simulink.sdi.getRun(id);
verifyEqual(testCase,double(run.SignalCount),10);
signal=getSignalByIndex(run,1);
verifyEqual(testCase,signal.Values.Time(:),d.r.time(:));
verifyEqual(testCase,signal.Values.Data(:),d.r.vehicle(:,1));
end
