function fig=fs_study_app(folder)
% Browse an evaluated design study and open two cases in the 3D replay app.
if nargin==0
    folder=uigetdir(pwd,'Open scored design study');
    if isequal(folder,0), fig=[]; return; end
end
folder=string(folder);
data=readtable(fullfile(folder,'study.csv'),'TextType','string');
meta=jsondecode(fileread(fullfile(folder,'study.json')));
assert(height(data)>0 && all(matches(data.Case,regexpPattern("^case-\d{3,}$"))) && ...
    numel(unique(data.Case))==height(data),'Invalid study case identifiers.');
files=fullfile(folder,data.Case,'replay.mat');
assert(all(isfile(files)),'The study is missing saved case replays.');
fig=uifigure('Name','FS EV | competition design study','Position',[80 80 1160 720]);
layout=uigridlayout(fig,[4 1],'RowHeight',{30,'2x','1x',44});
uilabel(layout,'Text',sprintf('%s | %s %s | %d feasible of %d designs', ...
    meta.event,meta.backend,meta.profile,nnz(data.Feasible),height(data)));
ax=uiaxes(layout,'Tag','StudyTradeoff');
hold(ax,'on');
front=logical(data.Pareto);
feasible=logical(data.Feasible);
measured=isfinite(data.Penalized_s) & isfinite(data.NetPackEnergy_kJ);
plotCases(feasible & ~front,[0.25 0.45 0.70],'Feasible');
plotCases(front,[0.05 0.55 0.35],'Pareto front');
plotCases(measured & ~feasible,[0.62 0.36 0.23],'Infeasible');
xlabel(ax,'Penalized time (s)');
ylabel(ax,'Net pack energy (kJ)');
grid(ax,'on');
if any(measured), legend(ax,'Location','best'); end
uitable(layout,'Data',data,'ColumnSortable',true,'Tag','StudyResults');

controls=uigridlayout(layout,[1 5],'ColumnWidth',{48,'1x',48,'1x',190});
uilabel(controls,'Text','Run A');
runA=uidropdown(controls,'Items',cellstr(data.Case),'ItemsData',1:height(data));
uilabel(controls,'Text','Run B');
runB=uidropdown(controls,'Items',cellstr(data.Case),'ItemsData',1:height(data), ...
    'Value',min(2,height(data)));
uibutton(controls,'Text','Compare in 3D','Tag','OpenStudyReplay','ButtonPushedFcn',@compare);

    function plotCases(rows,color,label)
        if ~any(rows), return; end
        scatter(ax,data.Penalized_s(rows),data.NetPackEnergy_kJ(rows),55,color,'filled', ...
            'DisplayName',label);
        text(ax,data.Penalized_s(rows),data.NetPackEnergy_kJ(rows),"  "+data.Case(rows), ...
            'Color',color,'VerticalAlignment','bottom');
    end
    function compare(~,~)
        fs_design_app(files(unique([runA.Value runB.Value],'stable')));
    end
end
