function c = chain(g,kin,p)
pi=g(1)*kin(2);
to=g(1)*p.chainRatio*p.chainEta;
if pi<0, to=g(1)*p.chainRatio/p.chainEta; end
c=[to;pi-to*kin(3)];
end
