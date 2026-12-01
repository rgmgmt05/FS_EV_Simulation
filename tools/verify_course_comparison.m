function verify_course_comparison(artifactRoot,output)
backends=["Simulink";"Full"];
files=strings(2,1);
folders=strings(2,1);
for i=1:2
    bundle=fullfile(artifactRoot,"MATLAB-"+backends(i)+"-synthetic-course");
    replay=dir(fullfile(bundle,"**","replay.mat"));
    assert(isscalar(replay),'Expected a unique replay for %s.',backends(i));
    folders(i)=replay.folder;
    files(i)=fullfile(replay.folder,replay.name);
end
report=fs_course_compare(folders,output);
assert(all(report.Status=="COMPLETE") && isequal(report.Backend,backends) && ...
    all(report.WheelEnvelopeOutsideSamples==0),'Expected two accepted course runs.');

fig=fs_design_app(files);
cleanup=onCleanup(@()delete(fig));
drawnow;
slider=findall(fig,'Type','uislider');
slider.Value=8;
slider.ValueChangedFcn(slider,[]);
drawnow;
markers=findall(fig,'Tag','ReplayTime');
assert(numel(markers)==2 && all([markers.Value]==8),'Replay plots did not follow the slider.');
force=findall(fig,'Tag','ReplayForces2');
native=load(files(2),'r','c');
[~,row]=min(abs(native.r.time-slider.Value));
expected=reshape(native.r.nativeWrench(row,:),6,4);
assert(isscalar(force) && max(abs(force.UData(:)-expected(1,:).'/1000))<1e-12, ...
    'The Full replay did not render the logged world tire forces.');
exportapp(fig,fullfile(output,"simulink-course-replay.png"));
end
