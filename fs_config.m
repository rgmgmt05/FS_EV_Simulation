function c = fs_config(profile,scenario,overrides)
% Read all configurable vehicle inputs, accepting a named or custom profile.
if nargin<1, profile="Baseline"; end
if nargin<2, scenario="Acceleration"; end
c.root=fileparts(mfilename('fullpath'));
cfg=fullfile(c.root,'config');
c.parameters=readtable(fullfile(cfg,'parameters.csv'),'TextType','string','Delimiter',',');
assert(all(isfinite(c.parameters.value)) && ...
    numel(unique(c.parameters.name))==height(c.parameters), ...
    'Parameter names must be unique and values finite.');
if nargin>=3
    assert(isstruct(overrides) && isscalar(overrides),'Expected scalar design override struct.');
    names=fieldnames(overrides);
    for i=1:numel(names)
        name=names{i};
        assert(ismember(string(name),["springF","springR","gearRatio","chainRatio","lsdVisc","lsdPre","lsdTBR"]), ...
            'Unsupported design parameter %s.',name);
        value=overrides.(name);
        validateattributes(value,{'double'},{'scalar','real','finite','nonnegative'});
        if strcmp(name,'lsdTBR'), assert(value>=1,'LSD bias ratio must be at least one.'); end
        if ~ismember(string(name),["lsdPre","lsdVisc"])
            assert(value>0,'Positive value required for %s.',name);
        end
        row=c.parameters.name==string(name);
        c.parameters.value(row)=value;
        c.parameters.basis(row)="Design study override";
        c.parameters.status(row)="provisional";
    end
end
c.p=cell2struct(num2cell(c.parameters.value),cellstr(c.parameters.name),1);
p=c.p;
assert(p.mass>2*(p.muF+p.muR) && all([p.muF p.muR p.Ixx p.Iyy p.Izz p.a p.b p.h p.radius]>0) && ...
    p.Ixx*p.Izz>p.Ixz^2,'Invalid mass, wheelbase, CG or inertia.');
assert(p.gearRatio>0 && p.chainRatio>0 && all([p.gearEta p.chainEta p.inverterEta p.motorEta]>0) && ...
    all([p.gearEta p.chainEta p.inverterEta p.motorEta]<=1),'Invalid ratio or efficiency.');
assert(p.socMin<p.socStart && p.socStart<p.socMax && p.packVmin<p.packVmax,'Invalid battery limits.');
profiles=readtable(fullfile(cfg,'profiles.csv'),'TextType','string');
if isnumeric(profile)
    c.variant=reshape(profile,1,[]);
    c.profile="Custom";
else
    ix=strcmpi(profiles.profile,string(profile));
    assert(nnz(ix)==1,'Unknown profile %s.',string(profile));
    c.variant=profiles{ix,2:6};
    c.profile=profiles.profile(ix);
end
assert(numel(c.variant)==5 && all(mod(c.variant,1)==0 & c.variant>=1 & ...
    c.variant<=[3 3 3 2 3]),'Invalid [LSD motor tire suspension battery] choice.');
% Resolve the fastest differential mode with a margin under RK4's stability bound.
carrierBound=p.torqueMax*p.gearRatio*p.chainRatio/(p.gearEta*p.chainEta);
slopes=[p.lsdVisc,(p.lsdPre+max(p.lsdDrive,p.lsdCoast)*carrierBound)/p.lsdSmooth, ...
    0.5*carrierBound*(p.lsdTBR-1)/(p.lsdTBR+1)/p.lsdSmooth];
maxStep=min(0.001,1.8*p.sideJ/(2*slopes(c.variant(1))+p.shaftC));
assert(isfinite(maxStep) && maxStep>0,'Invalid drive stiffness or inertia.');
c.step=0.001/max(1,ceil(0.001/maxStep));
scenarios=readtable(fullfile(cfg,'scenarios.csv'),'TextType','string');
ix=strcmpi(scenarios.name,string(scenario));
assert(nnz(ix)==1,'Unknown scenario %s.',string(scenario));
c.scenario=scenarios.name(ix);
c.scenarioID=scenarios.id(ix);
c.duration=scenarios.duration_s(ix);
c.initial=zeros(34,1);
c.initial(7)=scenarios.initial_speed_mps(ix);
c.initial(21:24)=c.initial(7)/p.radius;
c.initial(25)=p.socStart;
c.initial(27:29)=25;
c.initial(31:32)=c.initial(23:24);
c.tireMap=readmatrix(fullfile(cfg,'tire-example.csv'));
c.motorMap=readmatrix(fullfile(cfg,'motor-efficiency-example.csv'));
assert(size(c.tireMap,2)==4 && c.tireMap(1,1)==0 && c.tireMap(1,3)==0 && ...
    all(diff(c.tireMap(:,1))>0) && all(diff(c.tireMap(:,3))>0) && ...
    all(isfinite(c.tireMap(:))) && all(c.tireMap(:,[2 4])>=0,'all'),'Invalid tire map.');
assert(size(c.motorMap,2)==5 && c.motorMap(1,1)==0 && all(diff(c.motorMap(:,1))>0) && ...
    all(c.motorMap(:,2:end)>0 & c.motorMap(:,2:end)<=1,'all'),'Invalid efficiency map.');
hardpoints=readtable(fullfile(cfg,'hardpoints.csv'),'TextType','string');
[c.knc,c.kncQuality,c.kncLowerHinge]=fs_knc(hardpoints);
end
