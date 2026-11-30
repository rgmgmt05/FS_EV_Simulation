function d = nativeDriver(t,scenario)
% Extend the proven maneuvers with road-rate and per-corner excitation.
d=[driver(t,scenario);zeros(4,1)];
if scenario==8
    [~,d(15)]=pulse(t-1.30,0.32,0.018);
    [~,d(17)]=pulse(t-1.50,0.32,0.018);
elseif scenario>=101 && scenario<=104
    i=scenario-100;
    [b,bd]=pulse(t-1.0,0.40,0.018);
    [r,rd]=pulse(t-1.8,0.40,-0.018);
    d(8+i)=b+r;
    d(14+i)=bd+rd;
elseif scenario==105
    [d(9),d(15)]=pulse(t-1.0,0.30,-0.11);
end
end

function [d,v]=pulse(t,width,h)
d=0; v=0;
if t>=0 && t<=width
    d=h*sin(pi*t/width)^2;
    v=h*pi/width*sin(2*pi*t/width);
end
end
