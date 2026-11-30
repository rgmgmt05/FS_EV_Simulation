function passed = fs_test_metrics()
% Regression tests for event definitions; uses synthetic kinematics independent of FS_EV.
t=(0:7).';
n=numel(t);
r=struct;
r.time=t;
r.vehicle=zeros(n,9);
r.vehicle(:,1)=4*t;                 % m/s
r.vehicle(:,2)=4;
r.states=zeros(n,34);
r.states(:,1)=10+2*t.^2;            % world X: starts at 10 m
r.states(:,25)=0.8;
r.environment=zeros(n,14);
r.battery=zeros(n,12);
r.differential=zeros(n,9);
c=struct('profile',"Fixture",'scenario',"Acceleration",'p',struct('g',9.80665));

m=fs_metrics(r,c);
expectedDistanceTime=6+(75-72)/(98-72);    % x(6 s)=72 m, x(7 s)=98 m
expectedSpeedTime=5+(75/3.6-20)/4;        % 0-75 km/h in a different interval
assert(abs(m.Acceleration75m_s-expectedDistanceTime)<1e-12, ...
    '75-m event time is not interpolated from distance.');
assert(abs(m.Time0to75kmh_s-expectedSpeedTime)<1e-12, ...
    '0-75 km/h diagnostic time is incorrect.');
assert(m.Acceleration75m_s>m.Time0to75kmh_s, ...
    'Distance and speed metrics were conflated.');

% Unreachable thresholds must be distinguished from a zero-second result.
r.states(:,1)=10+4*t;
r.vehicle(:,1)=t;
m=fs_metrics(r,c);
assert(isnan(m.Acceleration75m_s) && isnan(m.Time0to75kmh_s), ...
    'Unreached event thresholds must return NaN.');

% Neither event metric is meaningful for a braking scenario.
c.scenario="Braking";
m=fs_metrics(r,c);
assert(isnan(m.Acceleration75m_s) && isnan(m.Time0to75kmh_s), ...
    'Event metrics must not be emitted for a non-acceleration scenario.');
passed=true;
end
