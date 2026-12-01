function commands=alignCourseCommand(sourceTime,commands,plantTime)
% Copy the last sampled command onto each continuous plant log timestamp.
[sourceTime,rows]=unique(sourceTime(:),'last');
assert(~isempty(sourceTime) && sourceTime(1)==plantTime(1), ...
    'Course commands are missing at the start of the simulation.');
samples=discretize(plantTime,[sourceTime;Inf]);
commands=commands(rows(samples),:);
end
