function test_lite_full_scenarios_octave(profile,selection)
% Run selected Lite conditions at their full requested durations.
% No Simscape Full and no real-car measurement or event-course correlation.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);
addpath(fullfile(root,'kernels'));
if nargin<1, profile='Baseline'; end
fid=fopen(fullfile(root,'config','scenarios.csv'),'r');
assert(fid>=0,'missing eight-scenario CSV');
cleanup=onCleanup(@() fclose(fid));
sc=textscan(fid,'%s%f%f%f','HeaderLines',1,'Delimiter',',');
assert(numel(sc{1})==8,'eight scenario definitions required');
if nargin<2, selection=1:8; end
assert(~isempty(selection) && all(ismember(selection,1:8)) && ...
    numel(unique(selection))==numel(selection),'Invalid scenario selection');
folder=fullfile(root,'results','lite-ci-full');
if ~exist(folder,'dir'),mkdir(folder);end
summary=fullfile(folder,['eight-scenario-' lower(profile) '.csv']);
fid=fopen(summary,'w');
assert(fid>=0,'missing output directory');
fprintf(fid,'scenario_id,scenario,requested_s,simulated_s,distance_x_m,final_speed_mps,peak_speed_mps,final_soc,net_terminal_j,max_abs_roll_rad,peak_lsd_slip_rad_s,time_75m_s\n');
fclose(fid);
completed=0;
for i=selection
    c=lite_octave_config(root,profile,sc{4}(i));
    c.scenarioID=sc{2}(i);
    c.duration=sc{3}(i);
    name=sc{1}{i};
    fprintf('START: %s, expected %.3f s, 34-state reduced model\n',name,c.duration);
    tic;
    r=fsd.liteRun(c,struct('Duration',c.duration, ...
        'SampleEvery',max(1,round(.01/c.step))));
    wall=toc;
    assert(abs(r.time(end)-c.duration)<=1e-10, ...
        'Scenario %s did not complete its requested duration.',name);
    assert(all(isfinite(r.states(:))) && all(isfinite(r.vehicle(:))) && ...
        all(isfinite(r.battery(:))) && all(isfinite(r.tires(:))), ...
        'Non-finite state/contact during %s.',name);
    assert(size(r.states,2)==34 && size(r.tires,2)==24, ...
        'Coupled Lite state dimension changed.');
    assert(max(max(abs(r.states(:,4:5))))<.65, ...
        'Unexpected vehicle rollover/pitch instability in %s.',name);
    assert(all(r.tires(:,9:12)>=0,'all'), ...
        'Negative unilateral tire contact in %s.',name);
    assert(max(max(abs(r.driveTorques(:,1:2))))<1e-12, ...
        'Front-drive torque appeared in RWD.');
    distance=r.states(end,1)-r.states(1,1);
    speed=r.vehicle(end,1);
    peakSpeed=max(r.vehicle(:,1));
    soc=r.states(end,25);
    energy=r.states(end,30);
    roll=max(abs(r.states(:,4)));
    slip=max(abs(r.differential(:,3)));
    time75=NaN;
    if i==1
        progress=r.states(:,1)-r.states(1,1);
        j=find(progress>=75,1,'first');
        if ~isempty(j)
            if j==1
                time75=r.time(1);
            else
                time75=r.time(j-1)+(75-progress(j-1))* ...
                    (r.time(j)-r.time(j-1))/(progress(j)-progress(j-1));
            end
        end
        assert(isfinite(time75) && time75>0 && time75<c.duration, ...
            'Acceleration did not achieve interpolated 75 m.');
    end
    fid=fopen(summary,'a');
    assert(fid>=0,'Cannot append scenario summary');
    fprintf(fid,'%d,%s,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n', ...
        c.scenarioID,name,c.duration,r.time(end),distance,speed, ...
        peakSpeed,soc,energy,roll,slip,time75);
    fclose(fid);
    csv=fullfile(folder,['scenario-' name '.csv']);
    fid=fopen(csv,'w');
    fprintf(fid,'time_s,world_x_m,world_y_m,speed_mps,yaw_rate_radps,roll_rad,front_left_fz_n,front_right_fz_n,rear_left_fz_n,rear_right_fz_n,soc,terminal_energy_j\n');
    fclose(fid);
    rows=[r.time,r.states(:,1:2),r.vehicle(:,1),r.vehicle(:,5), ...
        r.states(:,4),r.tires(:,9:12),r.states(:,25),r.states(:,30)];
    dlmwrite(csv,rows,'-append','delimiter',',','precision','%.12g');
    completed=completed+1;
    fprintf('PASS: %s full %.3fs, x=%.3fm, v=%.3fm/s, SOC=%.6f, wall=%.2fs\n', ...
        name,r.time(end),distance,speed,soc,wall);
end
assert(completed==numel(selection),'A selected scenario did not complete.');
fprintf('PASS: %d/%d full-duration synthetic %s scenarios.\n',completed,numel(selection),profile);
fprintf('Scope: continuous coupled equations, no native Multibody/full track-event validation.\n');
end
