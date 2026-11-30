function shaft = halfshafts(x,p)
shaft=p.shaftK*x(33:34)+p.shaftC*(x(31:32)-x(23:24));
end
