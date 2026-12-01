function path = chart(parent,name,filename,c,xy,includes)
% Embed the kernel, converting named parameters into indices of the model vector.
path=parent+"/"+name;
add_block("simulink/User-Defined Functions/MATLAB Function",path,'Position',[xy xy+[155 85]]);
if nargin<6, includes=strings(1,0); end
block=find(sfroot,'-isa','Stateflow.EMChart','Path',char(path));
assert(isscalar(block),'Could not resolve MATLAB Function %s.',path);
block.Script=fsd.chartSource(filename,c,includes);
end
