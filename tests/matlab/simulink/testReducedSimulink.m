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
