function path = chart(parent,name,filename,c,xy,includes)
% Embed the kernel, converting named parameters into indices of the model vector.
path=parent+"/"+name;
add_block("simulink/User-Defined Functions/MATLAB Function",path,'Position',[xy xy+[155 85]]);
source=fileread(filename);
if nargin>=6
    for dependency=includes
        source=[source newline fileread(dependency)]; %#ok<AGROW>
    end
end
tokens=regexp(source,'\<p\.([a-zA-Z]\w*)','tokens');
for i=1:numel(tokens)
    key=tokens{i}{1};
    ix=find(c.parameters.name==key);
    assert(isscalar(ix),'Unknown parameter %s in %s.',key,filename);
    source=regexprep(source,['\<p\.' key '\>'],sprintf('p(%d)',ix));
end
block=find(sfroot,'-isa','Stateflow.EMChart','Path',char(path));
assert(isscalar(block),'Could not resolve MATLAB Function %s.',path);
block.Script=source;
end
