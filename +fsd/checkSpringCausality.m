function checkSpringCausality(nominal,soft,stiff,configs,folder)
% Independently evaluate measured physical spring force and chassis motion.
% The three inputs must come from real protected Full Bump simulations.
arguments
    nominal (1,1) struct
    soft (1,1) struct
    stiff (1,1) struct
    configs (1,3) cell
    folder (1,1) string
end
traces={nominal,soft,stiff};
scaleExpected=[1 0.75 1.25];
names=["Nominal","Soft_PreloadMatched","Stiff_PreloadMatched"];
lawError=zeros(3,1);
preload=zeros(3,2);
forceRms=zeros(3,1);
springLawTolerance=zeros(3,1);
for j=1:3
    raw=traces{j};
    c=configs{j};
    assert(c.native.springPreloadCompensated && ...
        abs(c.native.springScaleActual-scaleExpected(j))<1e-12, ...
        'Full spring run is not the requested preload-matched configuration.');
    assert(isfield(raw,'springMotion') && size(raw.springMotion,2)==12 && ...
        isfield(raw,'chassisMotion') && size(raw.chassisMotion,2)==18, ...
        'Missing native Full spring/6-DOF body motion history.');
    p=c.p;
    k=[p.springF*scaleExpected(j) p.springF*scaleExpected(j) p.springR p.springR];
    d=[p.damperF p.damperF p.damperR p.damperR];
    L=raw.springMotion(:,2:3:12);
    Ldot=raw.springMotion(:,3:3:12);
    sensed=raw.springMotion(:,1:3:12);
    natural=c.native.springNatural;
    nominalLength=c.native.springNominal;
    assert(numel(natural)==4 && numel(nominalLength)==4 && ...
        all(isfinite(natural)) && all(isfinite(nominalLength)), ...
        'Missing effective natural length metadata.');
    % MathWorks block fm convention: positive repulsion. The axial spring
    % exerts repulsion for L < natural and damping opposes separation.
    predicted=(natural-L).*k-Ldot.*d;
    lawError(j)=max(abs(predicted-sensed),[],'all');
    springLawTolerance(j)=max(2,0.005*max(abs(predicted),[],'all'));
    assert(lawError(j)<springLawTolerance(j), ...
        'Physical spring force law and measured fm disagree in %s.',names(j));
    preload(j,:)=k(1:2).*(natural(1:2)-nominalLength(1:2));
    forceRms(j)=sqrt(mean(sum(sensed(:,1:2),2).^2));
end
preloadDeviation=max(abs(preload-preload(1,:)),[],'all');
assert(preloadDeviation<1e-6, ...
    'Stiffness perturbation altered nominal front static preload.');

endTime=min([nominal.time(end) soft.time(end) stiff.time(end)]);
assert(endTime>=2.5,'Full spring causal experiment requires >=2.5 s of Bump history.');
sample=(0:0.005:endTime).';
window=sample>=1.45 & sample<=min(2.8,endTime);
assert(nnz(window)>25);
response=zeros(numel(sample),5,3);
for j=1:3
    r=traces{j};
    data=[r.chassisMotion(:,3),r.states(:,4:5), ...
        sum(r.springMotion(:,1:3:4),2), ...
        sum(r.springMotion(:,2:3:5),2)];
    response(:,:,j)=interp1(r.time,data,sample,'linear');
end
delta=response(:,:,3)-response(:,:,2);
differenceRms=sqrt(mean(delta(window,:).^2,1));
% [chassis height (m), roll (rad), pitch (rad), front spring force (N),
%  front spring length (m)]. A zero body response with changed spring
%  force is evidence of disconnected or ineffective physical coupling.
assert(differenceRms(4)>1.0, ...
    'Perturbing front stiffness did not change physical front spring forces.');
assert(any(differenceRms(1:3)>[1e-5 1e-5 1e-5]), ...
    'Measured front spring perturbation did not change chassis 6-DOF motion.');

summary=table(names.',scaleExpected.',lawError,springLawTolerance, ...
    preload(:,1),preload(:,2),forceRms, ...
    'VariableNames',{'Case','FrontStiffnessScale','MaxForceLawError_N', ...
    'ForceLawTolerance_N','NominalPreloadFL_N','NominalPreloadFR_N','FrontForceRMS_N'});
writetable(summary,fullfile(folder,'front-spring-constitutive-law.csv'));
metric=["BodyHeave_m";"Roll_rad";"Pitch_rad";"FrontSpringForce_N";"FrontSpringLength_m"];
comparison=table(metric,differenceRms.', ...
    'VariableNames',{'Quantity','SoftVsStiff_PostBump_RMS'});
writetable(comparison,fullfile(folder,'front-spring-chassis-causal-response.csv'));
save(fullfile(folder,'front-spring-causal-history.mat'), ...
    'sample','response','window','scaleExpected','preload','summary','comparison');
fprintf('PASS front spring preload-matched causality: heave RMS %.6g m, force RMS %.6g N.\n', ...
    differenceRms(1),differenceRms(4));
end
