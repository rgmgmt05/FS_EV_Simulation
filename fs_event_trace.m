function trace = fs_event_trace(r,file,c)
% Export SI trajectory and pack signals from fs_run or fsd.simulate.
arguments
    r (1,1) struct
    file (1,1) string
    c (1,1) struct = struct()
end
t=r.time(:);
assert(numel(t)>=2 && all(diff(t)>0),'Event trace time must be strictly increasing.');
assert(size(r.states,1)==numel(t) && size(r.states,2)>=2 && ...
    size(r.vehicle,1)==numel(t) && size(r.vehicle,2)>=1 && ...
    size(r.battery,1)==numel(t) && size(r.battery,2)>=8, ...
    'Event trace time, position, speed and battery signals must align.');
samples=[t,r.states(:,1:2),r.vehicle(:,1),r.battery(:,[4 1 2 3 8 6 7])];
assert(all(isfinite(samples),'all') && all(r.vehicle(:,1)>=0),'Invalid event trace data.');
trace=array2table(samples,'VariableNames',{'time_s','x_m','y_m','speed_mps','pack_power_w', ...
    'soc','pack_voltage_v','pack_current_a','pack_temp_c','motor_temp_c','inverter_temp_c'});
wheelXY=[];
if isfield(c,'p')
    if isfield(r,'hubMotion')
        assert(isequal(size(r.hubMotion),[numel(t) 72]),'Expected four native hub observations.');
        wheelXY=r.hubMotion(:,reshape([1;2]+18*(0:3),1,[]));
    else
        wheelXY=fsd.planarWheelCenters(r.states,c.p);
    end
end
if ~isempty(wheelXY)
    assert(all(isfinite(wheelXY),'all'),'Nonfinite wheel center.');
    wheels=array2table(wheelXY,'VariableNames',{'fl_x_m','fl_y_m','fr_x_m','fr_y_m', ...
        'rl_x_m','rl_y_m','rr_x_m','rr_y_m'});
    trace=[trace wheels];
end
writetable(trace,file);
end
