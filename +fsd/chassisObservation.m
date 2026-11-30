function obs = chassisObservation(x,chassis,acceleration)
R=reshape(chassis(7:15),3,3);
obs=[hypot(x(7),x(8));R.'*acceleration(:);x(12);x(4:6);x(3)];
end
