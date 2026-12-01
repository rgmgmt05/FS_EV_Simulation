function route=readCourse(file)
% Import the four SI columns shared by the design app and command line.
data=readtable(file,'Delimiter',',');
columns={'arc_m','x_m','y_m','target_speed_mps'};
assert(all(ismember(columns,data.Properties.VariableNames)), ...
    'Course CSV must contain arc_m, x_m, y_m and target_speed_mps.');
route=data{:,columns};
fsd.validateCourse(route);
end
