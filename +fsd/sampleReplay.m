function replay=sampleReplay(r,interval)
% Keep exact solver samples near a regular display grid, including both ends.
displayTime=min((r.time(1):interval:r.time(end)).',r.time(end));
sourceRows=(1:numel(r.time)).';
rows=unique([interp1(r.time,sourceRows,displayTime,'nearest');sourceRows(end)]);
replay=r;
names=fieldnames(r);
for i=1:numel(names)
    values=r.(names{i});
    if isnumeric(values) && ismatrix(values) && size(values,1)==numel(r.time)
        replay.(names{i})=values(rows,:);
    end
end
replay.replaySampling=struct('interval_s',interval,'source_rows',numel(r.time));
end
