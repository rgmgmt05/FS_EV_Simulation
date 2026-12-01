function verify_delivery_models(kind)
% Generate the distributable diagrams and exercise their normal entry points.
if kind=="reduced"
    model=fs_build("Baseline");
    [r,c]=fs_run("Baseline","Acceleration");
    m=fs_metrics(r,c);
    assert(m.Acceleration75m_s>4.5 && m.Acceleration75m_s<6);
    close_system(model,0);
else
    driveline=fs_build_detailed("","Driveline");
    close_system(driveline,0);
    full=fs_build_detailed("","Full");
    cleanup=onCleanup(@()close_system(full,0));
    [r,c]=fsd.simulate(full,"Acceleration",Duration=2);
    assert(abs(r.time(end)-2)<1e-9 && max(r.vehicle(:,1))>5);
    assert(size(r.hubMotion,2)==72 && size(r.nativeWrench,2)==24 && c.profile=="Detailed");
end
end
