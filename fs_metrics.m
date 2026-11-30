function m = fs_metrics(r,c)
% Diagnostics and event metrics. Acceleration competition is a 75 m distance run.
% The 0-75 km/h time is a separate powertrain diagnostic, not a competition score.
t=r.time; v=r.vehicle(:,1); x=r.states;
a=r.vehicle(:,2)/c.p.g;
ref=r.environment(:,4);
tail=t>=max(0,t(end)-3);
reference=t>4 & ref>=0;
speedError=NaN;
if any(reference), speedError=sqrt(mean((v(reference)-ref(reference)).^2)); end
radius=NaN;
yaw=mean(r.vehicle(tail,5));
if abs(yaw)>0.1, radius=mean(v(tail))/abs(yaw); end

time75kmh=NaN;
time75m=NaN;
if strcmp(c.scenario,'Acceleration')
    % Straight-line event: longitudinal world displacement from the start.
    % Interpolate at the first crossing to remove log-sampling quantization.
    time75kmh=firstCrossing(t,v,75/3.6);
    time75m=firstCrossing(t,x(:,1)-x(1,1),75);
end

brakeDist=NaN;
if strcmp(c.scenario,'Braking')
    start=find(t>=1,1); stop=find(t>=1 & v<=0.5,1);
    if ~isempty(stop), brakeDist=x(stop,1)-x(start,1); end
end

m=table(c.profile,c.scenario,max(v)*3.6,v(end)*3.6,max(a),min(a), ...
    max(abs(r.vehicle(:,3)))/c.p.g,x(end,25),x(end,30)/3600000, ...
    -trapz(t,min(0,r.battery(:,4)))/3600000, ...
    max(abs(r.differential(:,3))),radius,speedError,time75kmh,time75m,brakeDist, ...
    'VariableNames',{'Profile','Scenario','PeakSpeed_kmh','EndSpeed_kmh','PeakAx_g','MinAx_g', ...
    'PeakAbsAy_g','FinalSOC','NetTerminal_kWh','Regen_kWh','PeakDiff_rad_s','SteadyRadius_m', ...
    'SpeedRMSE_mps','Time0to75kmh_s','Acceleration75m_s','BrakeDistance_m'});
end

function tc = firstCrossing(t,signal,threshold)
% Returns NaN if the requested threshold was not reached.
t=t(:); signal=signal(:);
assert(numel(t)==numel(signal) && numel(t)>=2 && all(diff(t)>0), ...
    'Metric signals must have matching strictly increasing timestamps.');
assert(all(isfinite(t)) && all(isfinite(signal)) && isfinite(threshold), ...
    'Metric inputs must be finite.');
tc=NaN;
idx=find(signal>=threshold,1,'first');
if isempty(idx), return; end
if idx==1, tc=t(1); return; end
y0=signal(idx-1); y1=signal(idx);
assert(y1>y0,'Invalid first threshold crossing.');
tc=t(idx-1)+(threshold-y0)*(t(idx)-t(idx-1))/(y1-y0);
end
