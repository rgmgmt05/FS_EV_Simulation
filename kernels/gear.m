function g = gear(m,kin,p)
pi=m(1)*kin(1);
to=m(1)*p.gearRatio*p.gearEta;
if pi<0, to=m(1)*p.gearRatio/p.gearEta; end
g=[to;pi-to*kin(2)];
end
