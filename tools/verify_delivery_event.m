function verify_delivery_event(event,folder)
score=fs_event_run(event,folder);
assert(string(score.status)=="COMPLETE",'Expected a completed %s run. Score: %s',event,jsonencode(score));
if event=="acceleration"
    assert(score.time_75m_s>4.5 && score.time_75m_s<6 && score.terminal_speed_mps>20);
else
    assert(score.gates_completed==score.gates_required);
    if event=="skidpad"
        assert(score.timed_right_s>0 && score.timed_left_s>0);
    elseif event=="endurance"
        assert(numel(score.lap_times_s)==2 && isempty(score.limit_violations));
    end
end
assert(isfinite(score.net_pack_energy_j) && isfile(fullfile(folder,'replay.mat')));
end
