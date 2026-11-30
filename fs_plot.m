function fs_plot(data,knc,profile,folder)
f=figure('Visible','off','Color','white','Position',[20 20 1130 720]);
cleanup=onCleanup(@() close(f)); %#ok<NASGU>
cases=fieldnames(data);
tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
ax=nexttile; hold(ax,'on'); grid(ax,'on'); xlabel(ax,'Time (s)'); ylabel(ax,'Speed (km/h)');
for key=["Acceleration","Braking","Endurance"]
    if isfield(data,key)
        r=data.(key); plot(ax,r.time,3.6*r.vehicle(:,1),'DisplayName',key);
        if key=="Endurance", plot(ax,r.time,3.6*r.environment(:,4),'--','DisplayName','Target'); end
    end
end
legend(ax,'Location','best');
ax=nexttile; hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
xlabel(ax,'World X (m)'); ylabel(ax,'World Y (m)');
for key=["StepSteer","Circle","Skidpad"]
    if isfield(data,key)
        r=data.(key); plot(ax,r.states(:,1),r.states(:,2),'DisplayName',key);
    end
end
legend(ax,'Location','best');
ax=nexttile; hold(ax,'on'); grid(ax,'on'); xlabel(ax,'Time (s)'); ylabel(ax,'Terminal power (kW)');
for key=["Acceleration","Braking","Endurance"]
    if isfield(data,key), r=data.(key); plot(ax,r.time,r.battery(:,4)/1000,'DisplayName',key); end
end
legend(ax,'Location','best');
ax=nexttile; hold(ax,'on'); grid(ax,'on'); xlabel(ax,'Time (s)'); ylabel(ax,'Axle speed difference (rad/s)');
for key=["Circle","Skidpad","SplitMu"]
    if isfield(data,key), r=data.(key); plot(ax,r.time,r.differential(:,3),'DisplayName',key); end
end
legend(ax,'Location','best'); sgtitle(f,profile+" — "+numel(cases)+" scenarios");
exportgraphics(f,fullfile(folder,profile+"-overview.png"),'Resolution',140);
if profile=="Baseline"
    clf(f);
    tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
    vals={rad2deg(knc{:,{'front_camber_rad','rear_camber_rad'}}), ...
        rad2deg(knc{:,{'front_toe_rad','rear_toe_rad'}}), ...
        1000*knc{:,{'front_stroke_m','rear_stroke_m'}}, ...
        knc{:,{'front_motion_ratio','rear_motion_ratio'}}};
    headings=["Camber (deg)","Bump steer (deg)","Damper stroke (mm)","Motion ratio (m/m)"];
    for i=1:numel(vals)
        ax=nexttile; plot(ax,1000*knc.bump_m,vals{i},'LineWidth',1.4); grid(ax,'on');
        xlabel(ax,'Wheel bump (mm)'); ylabel(ax,headings(i)); legend(ax,'Front','Rear','Location','best');
    end
    sgtitle(f,'Rigid 3D linkage kinematics — provisional hardpoints');
    exportgraphics(f,fullfile(folder,"suspension-knc.png"),'Resolution',140);
end
end
