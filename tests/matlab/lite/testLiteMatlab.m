function tests = testLiteMatlab()
tests=functiontests(localfunctions);
end

function setupOnce(testCase)
root=fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
end

function testEventDefinitions(testCase)
verifyTrue(testCase,fs_test_metrics());
end

function testThreeProfiles(testCase)
for profile=["Baseline","Detailed","Comparison"]
    [r,c]=fs_lite_run(profile,"Bump",struct('Duration',0.04));
    verifyEqual(testCase,string(c.profile),profile);
    verifyEqual(testCase,r.time(end),0.04,'AbsTol',1e-12);
    verifyTrue(testCase,all(isfinite(r.states),'all'));
    verifyEqual(testCase,r.driveTorques(:,1:2),zeros(numel(r.time),2));
    verifyGreaterThanOrEqual(testCase,min(r.tires(:,9:12),[],'all'),0);
end
end

function testAccelerationCompletes75m(testCase)
[r,c]=fs_lite_run("Baseline","Acceleration");
m=fs_metrics(r,c);
verifyEqual(testCase,r.time(end),c.duration,'AbsTol',1e-12);
verifyGreaterThan(testCase,m.Acceleration75m_s,4.5);
verifyLessThan(testCase,m.Acceleration75m_s,6.0);
end
