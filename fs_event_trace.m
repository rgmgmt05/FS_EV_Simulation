function trace = fs_event_trace(r,file)
% Export SI trajectory and pack signals from fs_run or fsd.simulate.
arguments
    r (1,1) struct
    file (1,1) string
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
writetable(trace,file);
end
