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
axesList=findall(fig,'Type','axes');
assert(numel(axesList)==3,'Expected synchronized scene and two time plots');
slider=findall(fig,'Type','uislider');
slider.Value=1.5;
slider.ValueChangedFcn(slider,[]);
drawnow;
assert(numel(findall(fig,'Type','patch'))==2,'Both vehicle setups must be visible');
markers=findall(fig,'Tag','ReplayTime');
assert(numel(markers)==2 && all([markers.Value]==1.5),'Time cursors did not follow slider');
exportapp(fig,fullfile(folder,'lite-design-app.png'));
end
