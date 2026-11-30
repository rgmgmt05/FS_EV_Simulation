function [r,c] = fs_lite_run(profile,scenario,options)
%FS_LITE_RUN Lightweight but four-wheel/6DOF dynamically coupled EV solver.
% Usage:
%   [r,c] = fs_lite_run("Baseline","Bump",struct("Duration",2));
%   [r,c] = fs_lite_run("Detailed","Acceleration");
%   [r,c] = fs_lite_run("Comparison","SplitMu");
%
% Uses the very same 34-state MATLAB kernels underlying FS_EV and the
% actual fs_config hardpoint-derived K&C map. Does not invoke Simulink or
% compile Simscape Multibody. Result is synthetic until team data exists.
if nargin<1 || isempty(profile), profile="Baseline"; end
if nargin<2 || isempty(scenario), scenario="Acceleration"; end
if nargin<3, options=struct(); end
overrides=struct();
if isfield(options,'Parameters'), overrides=options.Parameters; end
if isfield(options,'FrontSpringRate')
    assert(~isfield(overrides,'springF'),'Front spring rate specified twice.');
    overrides.springF=options.FrontSpringRate;
end
c=fs_config(profile,scenario,overrides);
if isfield(options,'Route') && ~isempty(options.Route) && ~isfield(options,'Duration')
    route=options.Route;
    assert(size(route,2)==4 && all(isfinite(route(:))) && mean(route(:,4))>0, ...
        'Expected finite arc, x, y and target speed columns.');
    options.Duration=ceil(1.25*route(end,1)/mean(route(:,4))+8);
end
r=fsd.liteRun(c,options);
r.options=options;
if isfield(r.options,'ProgressFcn'), r.options=rmfield(r.options,'ProgressFcn'); end
r.profile=char(c.profile);
r.scenario=char(c.scenario);
r.fidelity='Coupled 34-state reduced K&C, no native rigid-link constraints';
fprintf('Lite FS EV %s / %s: %.6g s, %d samples, fixed RK4 %.6g s.\n', ...
    c.profile,c.scenario,r.time(end),numel(r.time),r.step);
end
