function name = physicalPortName(block,identifier)
% Resolve an enabled physical port by API name or unique diagram label.
ports=simscape.connectionPortProperties(block);
names=string({ports.Name});
labels=string({ports.Label});
identifier=string(identifier);
match=names==identifier;
if ~any(match)
    match=~ismissing(labels) & labels==identifier;
end
if nnz(match)~=1
    shown=labels;
    shown(ismissing(shown))="<unlabeled>";
    error('fsd:PhysicalPortLookup', ...
        'Expected one enabled physical port for "%s" on %s. Available names (labels): %s.', ...
        identifier,block,strjoin(names+" ("+shown+")",", "));
end
name=names(match);
end
