function report = fs_lite_project(profiles,options)
%FS_LITE_PROJECT Reproduce the eight established FS EV scenarios without SLX.
% Usage:
%   fs_lite_project("Baseline",struct("DurationLimit",1)); % short diagnostic
%   fs_lite_project(["Baseline","Detailed","Comparison"]); % 24 full runs
%
% Uses fs_lite_run / fsd.liteRun. Full-duration completion here means the
% SIMULATED scenario horizon finished, not that a real Formula Student
% event course was followed or that car measurements were validated.
if nargin<1 || isempty(profiles)
    profiles=["Baseline","Detailed","Comparison"];
end
if nargin<2, options=struct(); end
profiles=string(profiles(:));
assert(~isempty(profiles) && all(ismember(profiles, ...
    ["Baseline","Detailed","Comparison"])), ...
    'Lite profile must be Baseline, Detailed or Comparison.');
root=fileparts(mfilename('fullpath'));
defaultDir=fullfile(root,'results','lite');
outputDir=string(pick(options,'OutputDir',defaultDir));
durationLimit=pick(options,'DurationLimit',Inf);
saveTraces=pick(options,'SaveTraces',false);
stopOnFail=pick(options,'StopOnFailure',true);
assert(isscalar(durationLimit) && durationLimit>0 && ~isnan(durationLimit), ...
    'DurationLimit must be a positive number or Inf.');
assert(isscalar(saveTraces) && ismember(saveTraces,[true false]), ...
    'SaveTraces must be logical.');
assert(isscalar(stopOnFail) && ismember(stopOnFail,[true false]), ...
    'StopOnFailure must be logical.');
if ~isfolder(outputDir), mkdir(outputDir); end
scenarios=readtable(fullfile(root,'config','scenarios.csv'),'TextType','string');
names=scenarios.name;
assert(height(scenarios)==8 && numel(unique(names))==8, ...
    'Expected eight distinct standard FS EV scenarios.');

row=0;
log=table('Size',[0 7], ...
    'VariableTypes',{'string','string','string','double','double','double','string'}, ...
    'VariableNames',{'Profile','Scenario','Status','Requested_s', ...
        'Simulated_s','Elapsed_s','Detail'});
metricRows=table;
for i=1:numel(profiles)
    for j=1:numel(names)
        profile=profiles(i); scenario=names(j);
        requested=scenarios.duration_s(j);
        target=min(requested,durationLimit);
        began=tic;
        status="FAIL"; actual=0; detail="";
        try
            [r,c]=fs_lite_run(profile,scenario,struct('Duration',target));
            actual=r.time(end);
            assert(all(isfinite(r.states),'all') && all(isfinite(r.tires),'all'), ...
                'Invalid vehicle state or tire contact.');
            assert(abs(actual-target)<1e-8,'Scenario stopped early.');
            if abs(actual-requested)<1e-8
                status="SIMULATED_FULL_HORIZON";
            else
                status="SHORT_ONLY";
            end
            one=fs_metrics(r,c);
            if isempty(metricRows), metricRows=one;
            else, metricRows=[metricRows;one]; end %#ok<AGROW>
            if saveTraces
                save(fullfile(outputDir,profile+"-"+scenario+".mat"), ...
                    'r','c','-v7');
                fs_event_trace(r,fullfile(outputDir,profile+"-"+scenario+"-trace.csv"));
            end
        catch problem
            detail=string(getReport(problem,'basic','hyperlinks','off'));
        end
        elapsed=toc(began);
        row=row+1;
        log(row,:)={profile,scenario,status,requested,actual,elapsed,detail};
        writetable(log,fullfile(outputDir,'lite-run-status.csv'));
        if ~isempty(metricRows)
            writetable(metricRows,fullfile(outputDir,'lite-metrics.csv'));
        end
        fprintf('[LITE] %s/%s: %s, %.3f/%.3f s, wall %.2f s\n', ...
            profile,scenario,status,actual,requested,elapsed);
        if status=="FAIL" && stopOnFail
            error('fsd:LiteScenarioFailure', ...
                'Lite %s/%s failed. %s',profile,scenario,detail);
        end
    end
end
report=struct('status',log,'metrics',metricRows, ...
    'outputDirectory',outputDir,'scope', ...
    "SYNTHETIC_34STATE_REDUCED_KNC_NOT_MULTIBODY", ...
    'allFullHorizons',all(log.Status=="SIMULATED_FULL_HORIZON"));
end

function result=pick(options,name,default)
if isfield(options,name), result=options.(name);else,result=default;end
end
