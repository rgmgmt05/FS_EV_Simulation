function [lo,weight]=fs_lookup_interval(axis,value)
% Linear interval for a finite scalar on a strictly increasing grid.
lo=1; hi=numel(axis);
while hi-lo>1
    middle=floor((lo+hi)/2);
    if value<axis(middle)
        hi=middle;
    else
        lo=middle;
    end
end
weight=(value-axis(lo))/(axis(hi)-axis(lo));
end
