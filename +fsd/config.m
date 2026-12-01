function c = config(scenario,overrides)
if nargin<2, overrides=struct(); end
c=fs_config("Detailed",scenario,overrides);
file=fullfile(c.root,"config","native-coupling.csv");
native=readtable(file,'Delimiter',',','TextType','string');
assert(numel(unique(native.name))==height(native) && all(isfinite(native.value)), ...
    'Native parameter names must be unique and values must be finite.');
c.native=cell2struct(num2cell(native.value),cellstr(native.name),1);
end
