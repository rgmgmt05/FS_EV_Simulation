function runID = fs_sdi_run(r,runName)
% Import time-aligned Lite or reduced Simulink results into Data Inspector.
arguments
    r (1,1) struct
    runName (1,1) string = "FS EV simulation"
end
t=r.time(:);
assert(numel(t)>=2 && all(isfinite(t)) && all(diff(t)>0), ...
    'SDI import requires at least two strictly increasing finite timestamps.');
values=[r.vehicle(:,1),r.states(:,[4 6 12]),r.tires(:,9:12),r.states(:,25),r.battery(:,4)];
names=["Vehicle speed","Body roll","Yaw angle","Body yaw rate", ...
    "FL normal load","FR normal load","RL normal load","RR normal load","Pack SOC","Pack terminal power"];
units=["m/s","rad","rad","rad/s","N","N","N","N","1","W"];
assert(size(values,1)==numel(t) && all(isfinite(values),'all'),'SDI channels must be finite and time aligned.');
data=Simulink.SimulationData.Dataset;
for i=1:numel(names)
    signal=timeseries(values(:,i),t,'Name',char(names(i)));
    signal.DataInfo.Units=char(units(i));
    data=data.addElement(signal,char(names(i)));
end
runID=Simulink.sdi.createRun(char(runName),'vars',data);
end
