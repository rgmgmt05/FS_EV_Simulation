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

function testCourseCursorKeepsWindowAndEndpoint(testCase)
route=[0 0 0 2;2 2 0 4;4 4 0 0];
[steer,speed,arc]=fsd.courseCommand([3 0 0 0],1,route,1.6,0.43,0.5);
verifyEqual(testCase,[steer speed arc],[0 3.5 1.5],'AbsTol',1e-12);
[steer,speed,arc]=fsd.courseCommand([4 0 0 0],4,route,1.6,0.43,0.5);
verifyEqual(testCase,[steer speed arc],[0 0 4],'AbsTol',1e-12);
end

function testCourseStudyPreservesExistingInputs(testCase)
fixture=matlab.unittest.fixtures.TemporaryFolderFixture;
testCase.applyFixture(fixture);
routeFile=fullfile(fixture.Folder,'input.csv');
protected=fullfile(fixture.Folder,'route.csv');
route=array2table([0 0 0 6;1 1 0 6], ...
    'VariableNames',{'arc_m','x_m','y_m','target_speed_mps'});
writetable(route,routeFile);
writelines("existing course data",protected);
original=fileread(protected);
event=fullfile(fileparts(which('fs_course_study')),'config','events','autocross-synthetic.json');
candidate=table(3.4,'VariableNames',{'chainRatio'});
verifyError(testCase,@()fs_course_study(routeFile,event,candidate,fixture.Folder),'fsd:StudyOutputExists');
verifyEqual(testCase,fileread(protected),original);
end
