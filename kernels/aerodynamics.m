function a = aerodynamics(x,d,p)
% Forward drag (signed), downward load, original body pitch moment.
air=x(7)-d(13);
drag=-0.5*p.airDensity*p.dragArea*air*abs(air);
down=0.5*p.airDensity*p.liftArea*air^2;
moment=(p.a*p.aeroFront-p.b*(1-p.aeroFront))*down;
a=[drag;down;moment];
end
