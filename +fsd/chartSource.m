function source=chartSource(filename,c,includes)
% Embed kernel dependencies and replace named parameters with vector indices.
if nargin<3, includes=strings(1,0); end
source=fileread(filename);
for dependency=includes
    source=[source newline fileread(dependency)]; %#ok<AGROW>
end
if contains(source,'fs_lookup_interval(')
    lookup=fileread(fullfile(c.root,'kernels','fs_lookup_interval.m'));
    source=[source newline lookup];
end
tokens=regexp(source,'\<p\.([a-zA-Z]\w*)','tokens');
for i=1:numel(tokens)
    key=tokens{i}{1};
    index=find(c.parameters.name==key);
    assert(isscalar(index),'Unknown parameter %s in %s.',key,filename);
    source=regexprep(source,['\<p\.' key '\>'],sprintf('p(%d)',index));
end
end
