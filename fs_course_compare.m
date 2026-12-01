function comparison=fs_course_compare(folders,output)
% Compare independently scored replays of the same course.
arguments
    folders (:,1) string
    output (1,1) string
end
assert(numel(folders)>=2,'Provide at least two scored run folders.');
profiles=strings(numel(folders),1);
status=profiles;
ratio=zeros(size(folders));
elapsed=nan(size(folders));
penalty=zeros(size(folders));
energy=elapsed;
cones=elapsed;
wheelOutside=elapsed;
fig=figure('Visible','off','Position',[0 0 1000 700]);
cleanup=onCleanup(@()close(fig));
layout=tiledlayout(fig,2,2);
map=nexttile(layout,[1 2]);
hold(map,'on');
for i=1:numel(folders)
    data=load(fullfile(folders(i),"replay.mat"),'r','c');
    score=jsondecode(fileread(fullfile(folders(i),"score.json")));
    route=data.r.options.Route;
    if i==1
        reference=route;
        event=string(score.event);
        plot(map,route(:,2),route(:,3),'k:','DisplayName','Course reference');
    else
        assert(isequal(route,reference) && event==string(score.event), ...
            'All cases must use the same route, speed reference and event.');
    end
    profiles(i)=data.c.profile;
    ratio(i)=data.c.p.chainRatio;
    status(i)=score.status;
    if isfield(score,'elapsed_s')
        elapsed(i)=score.elapsed_s;
    elseif isfield(score,'lap_times_s')
        elapsed(i)=sum(score.lap_times_s);
    end
    if isfield(score,'cone_penalty_s'), penalty(i)=score.cone_penalty_s; end
    if isfield(score,'net_pack_energy_j'), energy(i)=score.net_pack_energy_j/1000; end
    if isfield(score,'cone_hits'), cones(i)=numel(score.cone_hits); end
    if isfield(score,'wheel_envelope_outside_samples')
        wheelOutside(i)=score.wheel_envelope_outside_samples;
    end
    label=compose("%s %.2f",profiles(i),ratio(i));
    plot(map,data.r.states(:,1),data.r.states(:,2),'DisplayName',label);
end
axis(map,'equal'); grid(map,'on'); legend(map,'Location','eastoutside');
xlabel(map,'X (m)'); ylabel(map,'Y (m)');
labels=compose("%s %.2f",profiles,ratio);
timeAxes=nexttile(layout);
bar(timeAxes,[elapsed penalty],'stacked');
ylabel(timeAxes,'Seconds'); grid(timeAxes,'on');
legend(timeAxes,{'Elapsed','Cone penalties'},'Location','best');
energyAxes=nexttile(layout);
bar(energyAxes,energy);
ylabel(energyAxes,'Net terminal energy (kJ)'); grid(energyAxes,'on');
set([timeAxes energyAxes],'XTick',1:numel(folders),'XTickLabel',labels);
comparison=table(profiles,ratio,status,elapsed,penalty,elapsed+penalty,energy,cones,wheelOutside, ...
    'VariableNames',{'Profile','ChainRatio','Status','Elapsed_s','ConePenalty_s','Penalized_s','NetPackEnergy_kJ', ...
    'ConeHits','WheelEnvelopeOutsideSamples'});
if ~isfolder(output), mkdir(output); end
writetable(comparison,fullfile(output,"event-comparison.csv"));
exportgraphics(fig,fullfile(output,"event-comparison.png"));
end
