function rate = frontSpin(tr,br,p)
% Passive wheel spin, with independent per-corner torque from the contact model.
rate=(tr(1:2,4)-br(1:2))/p.wheelJ;
end
