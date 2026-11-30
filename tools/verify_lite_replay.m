function verify_lite_replay(folder)
% Render the production design app using two saved, short synthetic runs.
files=strings(1,2);
rates=[39000 46800];
for i=1:2
    opts=struct('Duration',1.65,'FrontSpringRate',rates(i));
    [r,c]=fs_lite_run("Baseline","Bump",opts);
    files(i)=fullfile(folder,sprintf('setup-%d.mat',i));
    save(files(i),'r','c','-v7');
end
fig=fs_design_app(files);
cleanup=onCleanup(@() delete(fig));
drawnow;
scene=findall(fig,'Tag','ReplayScene');
valueAxes=findall(fig,'Tag','ReplayValueAxes');
rollAxes=findall(fig,'Tag','ReplayRollAxes');
assert(isscalar(scene) && isscalar(valueAxes) && isscalar(rollAxes), ...
    'Expected synchronized scene and two time plots');
slider=findall(fig,'Type','uislider');
assert(numel(slider.MajorTicks)==6,'Replay timeline needs six evenly spaced labels');
slider.Value=1.5;
slider.ValueChangedFcn(slider,[]);
drawnow;
signal=findall(fig,'Tag','ReplaySignal');
signal.Value='FL damper travel';
signal.ValueChangedFcn(signal,[]);
drawnow;
vehicles=findall(scene,'Type','patch');
assert(numel(vehicles)==2 && all(strcmp({vehicles.Visible},'on')), ...
    'Both vehicle setups must be visible');
markers=findall(fig,'Tag','ReplayTime');
assert(numel(markers)==2 && all([markers.Value]==1.5),'Time cursors did not follow slider');
line=findobj(valueAxes,'Type','line','DisplayName','B Baseline/Bump 46800 N/m');
assert(isscalar(line) && max(abs(line.YData(:)-1000*r.suspension(:,13)))<1e-10, ...
    'Front damper plot did not use the saved stroke in millimeters');
existing=Simulink.sdi.getAllRunIDs;
cleanupRuns=onCleanup(@()deleteNewRuns(existing));
inspector=findall(fig,'Tag','OpenInSDI');
assert(isscalar(inspector) && strcmp(inspector.Enable,'on'),'SDI action must be enabled');
inspector.ButtonPushedFcn(inspector,[]);
ids=setdiff(Simulink.sdi.getAllRunIDs,existing);
assert(numel(ids)==2,'Expected two SDI imports');
for id=reshape(ids,1,[])
    run=Simulink.sdi.getRun(id);
    assert(double(run.SignalCount)==10,'Incorrect SDI channel count');
end
inspector.ButtonPushedFcn(inspector,[]);
assert(isequal(ids,setdiff(Simulink.sdi.getAllRunIDs,existing)), ...
    'Opening SDI again must reuse the imported runs');
exportapp(fig,fullfile(folder,'lite-design-app.png'));
end

function deleteNewRuns(existing)
ids=setdiff(Simulink.sdi.getAllRunIDs,existing);
for id=reshape(ids,1,[])
    Simulink.sdi.deleteRun(id);
end
end
