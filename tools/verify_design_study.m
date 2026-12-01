function verify_design_study(route,event,folder)
% Verify the actual Lite study, independent scores and selection in the UI.
front=fsd.studyFront([10 5;11 4;10 6;9 3;10 5;NaN 1],[true;true;true;false;true;true]);
assert(isequal(front,[true;true;false;false;true;false]), ...
    'Pareto selection must exclude dominated, invalid and incomplete runs and honor ties.');
c=fs_config("Detailed","Acceleration");
grid=combinations(c.p.chainRatio*[1 1.10],c.p.springF*[1 1.20]);
grid.Properties.VariableNames={'chainRatio','springF'};
study=fs_course_study(route,event,grid,folder,Profile="Detailed");
assert(height(study)==4 && all(study.Feasible) && any(study.Pareto) && ...
    max(study.Penalized_s)-min(study.Penalized_s)>1e-4 && ...
    max(study.NetPackEnergy_kJ)-min(study.NetPackEnergy_kJ)>1e-3, ...
    'The matched candidates must produce comparable, distinct outcomes.');
for i=1:height(study)
    caseFolder=fullfile(folder,study.Case(i));
    d=load(fullfile(caseFolder,'replay.mat'),'c');
    assert(d.c.p.chainRatio==grid.chainRatio(i) && d.c.p.springF==grid.springF(i), ...
        'A design variable did not reach the simulated case.');
end
partial=fs_course_study(route,event,grid(1,:),fullfile(folder,"incomplete"), ...
    Profile="Detailed",Duration=0.20);
assert(partial.Status=="DNF" && ~partial.Feasible && ~partial.Pareto, ...
    'A partial course must remain visible and ineligible.');

fig=fs_study_app(folder);
cleanup=onCleanup(@()delete(fig));
drawnow;
list=findall(fig,'Tag','StudyResults');
assert(isscalar(list) && isequal(list.Data.Case,study.Case) && height(list.Data)==4);
ax=findall(fig,'Tag','StudyTradeoff');
assert(isscalar(ax) && numel(findobj(ax,'Type','scatter'))>=1);
exportapp(fig,fullfile(folder,"design-study.png"));
button=findall(fig,'Tag','OpenStudyReplay');
button.ButtonPushedFcn(button,[]);
replay=findall(groot,'Tag','FSDesignReplay');
assert(isscalar(replay),'The selected pair did not open a replay.');
cleanupReplay=onCleanup(@()delete(replay));
drawnow;
assert(numel(findall(replay,'Tag','ReplayTime'))==2 && ...
    isscalar(findall(replay,'Tag','ReplayForces2')),'Both study cases must be loaded.');
end
