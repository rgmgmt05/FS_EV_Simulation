function logSignal(system,source,name,xy)
key="Log_"+name;
add_block("simulink/Sinks/To Workspace",system+"/"+key,'VariableName',name, ...
    'SaveFormat','Timeseries','Position',[xy xy+[122 25]]);
fsd.line(system,source,key+"/1");
end
