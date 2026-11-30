function d = driver(t,scenario)
% Throttle, brake, bicycle steering, target speed, four mu, four road z, wind, ambient.
d = [0;0;0;-1;ones(4,1);zeros(4,1);0;25];
switch scenario
    case 1
        d(1) = min(max((t-0.25)/0.45,0),1);
    case 2
        d(4) = 18;
        if t >= 1, d(2)=min((t-1)/0.35,0.82); d(4)=-1; end
    case 3
        d(4) = 12;
        d(3) = 0.105*min(max((t-1.7)/0.3,0),1);
    case 4
        d(4) = 9;
        d(3) = 0.16*min(max((t-0.8)/1,0),1);
    case 5
        d(4) = 8.3;
        d(3) = 0.166*(min(max((t-0.6)/0.7,0),1)-2*min(max((t-10.5)/0.9,0),1));
    case 6
        d(4) = 13 + 4*sin(2*pi*t/15) + 0.9*sin(2*pi*t/6);
        d(3) = 0.055*sin(2*pi*t/12)+0.022*sin(2*pi*t/7);
        d(13) = 1.2*sin(2*pi*t/12);
    case 7
        d(1) = 0.85*min(max((t-0.25)/0.6,0),1);
        d(7)=0.38;
        d(3) = -0.035*min(max((t-1)/0.8,0),1);
    case 8
        d(4) = 8;
        for i=1:4
            bumpTime = t-1.3-0.20*double(i>2);
            if mod(i,2)==1 && bumpTime>=0 && bumpTime<=0.32
                d(8+i) = 0.018*sin(pi*bumpTime/0.32)^2;
            end
        end
end
end
