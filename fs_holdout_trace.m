function trace = fs_holdout_trace(r,file)
% Export comparable vehicle observations from fs_run or fsd.simulate.
arguments
    r (1,1) struct
    file (1,1) string
end
t=r.time(:);
assert(numel(t)>=2 && all(isfinite(t)) && t(1)>=0 && all(diff(t)>0), ...
    'Holdout timestamps must be nonnegative and strictly increasing.');
assert(size(r.states,1)==numel(t) && size(r.states,2)>=25 && ...
    size(r.battery,1)==numel(t) && size(r.battery,2)>=4, ...
    'Holdout position, vehicle states and battery data must align.');
values=[t,r.states(:,[1 2 7 12 4 21:25]),r.battery(:,4)];
assert(all(isfinite(values),'all'),'Non-finite holdout observations.');
trace=array2table(values,'VariableNames',{'time_s','x_m','y_m','u_mps','yaw_rate_radps','roll_rad', ...
    'wheel_fl_radps','wheel_fr_radps','wheel_rl_radps','wheel_rr_radps','soc','pack_power_w'});
writetable(trace,file);
end
