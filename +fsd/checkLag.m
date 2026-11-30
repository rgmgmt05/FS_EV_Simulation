function checkLag(reference,variants,folder)
% Compare vehicle speed, measured regenerative motor work and LSD slip.
sample=(0:0.002:reference.time(end)).';
nominal=channels(reference,sample);
result=zeros(numel(variants),4);
for i=1:numel(variants)
    response=channels(variants{i},sample);
    result(i,:)=[rms(response(:,1)-nominal(:,1)),rms(response(:,2)-nominal(:,2)), ...
        trapz(sample,response(:,3)),trapz(sample,nominal(:,3))];
end
result=addvars(array2table(result,'VariableNames', ...
    {'SpeedRMS_mps','LSDSpeedRMS_radps','RegenWork_J','NominalRegenWork_J'}), ...
    [0.5;2],'Before',1,'NewVariableNames','LagFactor');
writetable(result,fullfile(folder,'braking-lag-sensitivity.csv'));
assert(all(result.SpeedRMS_mps<0.10 & result.LSDSpeedRMS_radps<0.5 & ...
    abs(result.RegenWork_J-result.NominalRegenWork_J)<0.02*result.NominalRegenWork_J), ...
    'Braking response changed outside the lag sensitivity tolerances.');
end

function values=channels(r,sample)
power=r.nativeTorque(:,1).*r.nativeOmega(:,1);
values=interp1(r.time,[r.states(:,7) r.differential(:,3) max(0,-power)],sample);
end
