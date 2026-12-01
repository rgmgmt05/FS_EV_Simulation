function front=studyFront(objectives,feasible)
% Keep feasible cases that no other feasible case improves without a loss.
front=false(size(feasible));
rows=find(feasible & all(isfinite(objectives),2));
values=objectives(rows,:);
for i=1:numel(rows)
    better=all(values<=values(i,:),2) & any(values<values(i,:),2);
    front(rows(i))=~any(better);
end
end
