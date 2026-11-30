function exportFullWrenchHistory(r,path)
% Export the exact Full world-frame wrench and motion log used by
% tools/audit_full_wrench_power.py for independent power accounting.
arguments
    r (1,1) struct
    path (1,1) string
end
names=["requestedWrenches","appliedWrenches","hubMotion","chassisMotion"];
widths=[30 30 72 18];
assert(isfield(r,'time'),'Missing Full time-series time vector.');
time=r.time(:);
assert(numel(time)>=2 && all(isfinite(time)) && ...
    all(diff(time)>0),'Invalid Full time vector.');
parts=cell(1,numel(names));
head="time_s";
for i=1:numel(names)
    name=names(i);
    assert(isfield(r,name),'Missing Full physics packet %s.',name);
    packet=r.(name);
    assert(ismatrix(packet) && size(packet,1)==numel(time) && ...
        size(packet,2)==widths(i) && all(isfinite(packet),'all'), ...
        'Unexpected Full packet shape or nonfinite data: %s',name);
    parts{i}=packet;
    switch name
        case "requestedWrenches"
            prefix="requested";
        case "appliedWrenches"
            prefix="applied";
        case "hubMotion"
            prefix="hub";
        otherwise
            prefix="chassis";
    end
    head=[head prefix+"_"+string(0:widths(i)-1)]; %#ok<AGROW>
end
data=[time parts{:}];
assert(numel(head)==size(data,2),'CSV column count mismatch.');
writetable(array2table(data,'VariableNames',cellstr(head)),path);
end
