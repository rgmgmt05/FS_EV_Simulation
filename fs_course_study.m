function study=fs_course_study(routeFile,eventFile,candidates,folder,opts)
% Score a finite set of vehicle designs on one event and rank its trade-offs.
arguments
    routeFile (1,1) string
    eventFile (1,1) string
    candidates table
    folder (1,1) string
    opts.Profile (1,1) string = "Baseline"
    opts.Backend (1,1) string {mustBeMember(opts.Backend,["Lite","Simulink","Full"])} = "Lite"
    opts.Duration (1,1) double = NaN
    opts.EnergyLimit_kJ (1,1) double {mustBeNonnegative} = Inf
end
assert(height(candidates)>0 && width(candidates)>0,'Supply at least one design and parameter column.');
names=string(candidates.Properties.VariableNames);
if opts.Backend=="Full"
    assert(strcmpi(opts.Profile,"Detailed") && all(ismember(names,["springF","springR","gearRatio","chainRatio"])), ...
        'Full studies use Detailed and accept spring rates, reduction gear ratio and chain ratio.');
end
for name=names
    values=candidates.(name);
    assert(isa(values,'double') && iscolumn(values) && isreal(values) && all(isfinite(values)), ...
        'Design parameter %s must contain one finite double per case.',name);
end
assert(height(unique(candidates))==height(candidates),'Remove duplicate design candidates.');
event=jsondecode(fileread(eventFile));
eventType=string(event.event);
assert(ismember(eventType,["acceleration","autocross","skidpad","endurance"]), ...
    'Choose a supported competition event document.');
straight=eventType=="acceleration";
if straight
    assert(routeFile=="" && isnan(opts.Duration), ...
        'Standing 75 m acceleration uses its standard full-horizon maneuver.');
else
    fsd.readCourse(routeFile);
end
folder=fsd.outputFolder(folder);
reserved=fullfile(folder,["route.csv","event.json","study.json","candidates.csv","study.csv"]);
assert(isempty(dir(fullfile(folder,'case-*'))) && ~any(isfile(reserved) | isfolder(reserved)), ...
    'fsd:StudyOutputExists','Use a different output folder to preserve existing study files.');
studyRoute=fullfile(folder,'route.csv');
studyEvent=fullfile(folder,'event.json');
if ~straight, copyfile(routeFile,studyRoute); end
copyfile(eventFile,studyEvent);
metadata=struct('event',string(event.event),'profile',opts.Profile,'backend',opts.Backend, ...
    'energy_limit_kj',opts.EnergyLimit_kJ,'requested_duration_s',opts.Duration, ...
    'matlab',version,'revision',getenv('GITHUB_SHA'));
writelines(jsonencode(metadata,PrettyPrint=true),fullfile(folder,'study.json'));
writetable(candidates,fullfile(folder,'candidates.csv'));

n=height(candidates);
ids=compose("case-%03d",(1:n).');
status=strings(n,1);
elapsed=nan(n,1);
penalty=elapsed;
energy=elapsed;
for i=1:n
    caseFolder=fullfile(folder,ids(i));
    fprintf('Scoring design %d of %d (%s)\n',i,n,opts.Backend);
    design=table2struct(candidates(i,:));
    if straight
        score=fs_event_run(eventType,caseFolder,Profile=opts.Profile,Backend=opts.Backend, ...
            Parameters=design,CourseFile=studyEvent);
        if isscalar(score.time_75m_s)
            elapsed(i)=score.time_75m_s;
            penalty(i)=0;
        end
    else
        [~,~]=fs_course_run(studyRoute,caseFolder,Profile=opts.Profile,Backend=opts.Backend, ...
            Parameters=design,Duration=opts.Duration);
        score=fsd.scoreTrace(fullfile(caseFolder,'trace.csv'),studyEvent,fullfile(caseFolder,'score.json'));
        if isfield(score,'elapsed_s'), elapsed(i)=score.elapsed_s; end
        if isfield(score,'cone_penalty_s'), penalty(i)=score.cone_penalty_s; end
    end
    status(i)=score.status;
    if isfield(score,'net_pack_energy_j') && isscalar(score.net_pack_energy_j)
        energy(i)=score.net_pack_energy_j/1000;
    end
end
penalized=elapsed+penalty;
feasible=status=="COMPLETE" & isfinite(penalized) & isfinite(energy) & energy<=opts.EnergyLimit_kJ;
front=fsd.studyFront([penalized energy],feasible);
study=[table(ids,status,feasible,front,elapsed,penalty,penalized,energy, ...
    'VariableNames',{'Case','Status','Feasible','Pareto','Elapsed_s','ConePenalty_s','Penalized_s','NetPackEnergy_kJ'}), ...
    candidates];
writetable(study,fullfile(folder,'study.csv'));
end
