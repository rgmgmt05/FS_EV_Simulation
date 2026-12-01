function verify_design_finalist(studyFolder,output)
% Re-evaluate the fastest feasible changed design on native Full.
data=readtable(fullfile(studyFolder,'study.csv'),'TextType','string');
changed=data.Feasible & data.Case~="case-001";
choices=sortrows(data(changed,:),{'Penalized_s','NetPackEnergy_kJ','Case'});
assert(~isempty(choices),'No feasible modified design to confirm.');
pick=choices(1,:);
parameters=pick(:,{'chainRatio','springF'});
full=fs_course_study(fullfile(studyFolder,'route.csv'),fullfile(studyFolder,'event.json'), ...
    parameters,output,Profile="Detailed",Backend="Full");
assert(full.Feasible,'The selected Lite design must remain feasible in Full.');
matched=[fullfile(studyFolder,pick.Case);fullfile(output,full.Case)];
result=fs_course_compare(matched,output);
assert(isequal(result.Backend,["Lite";"Full"]) && all(result.Status=="COMPLETE") && ...
    all(result.WheelEnvelopeOutsideSamples==0),'The matched candidate must complete with both backends.');
writelines(pick.Case,fullfile(output,'lite-candidate.txt'));
end
