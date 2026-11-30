function test_lite_table_kernels_octave(root,output)
% Same deterministic inputs for current and pinned reference kernel trees.
addpath(root,fullfile(root,'kernels'));
trace=[];
motorCases=zeros(84,12);
caseIndex=0;
for profile={'Detailed','Comparison'}
    c=lite_octave_config(root,profile{1},8);
    p=c.p;
    c.scenarioID=8; c.duration=.12;
    x=c.initial; x(4)=.01; x(13)=.006; x(14)=-.01; x(16)=.08;
    x(21:24)=[40;21;48;34]; x(31:32)=[42;35];
    d=[.9;0;.12;-1;1;.45;1;.4;zeros(5,1);25];
    tic;
    r=fsd.liteRun(c,struct('X0',x,'SampleEvery',max(1,round(.002/c.step)), ...
        'DriverFcn',@(t,id)d));
    fprintf('%s fixed-step integration wall seconds %.3f\n',profile{1},toc);
    trace=[trace; r.time,r.states,r.motor,r.tires,r.suspension]; %#ok<AGROW>
    for speed=[0 150 299 1000 1800 -1800]
        for request=[-160 -55 0 25 35 110 150]
            wide=[0;0;0;0;0;-Inf;Inf];
            tight=[0;0;0;0;0;-1000;2800];
            useMap=c.variant; useMap(2)=2;
            a=motor(request,[speed;0;0],wide,useMap,p,c.motorMap);
            b=motor(request,[speed;0;0],tight,useMap,p,c.motorMap);
            caseIndex=caseIndex+1;
            motorCases(caseIndex,:)=[a;b].';
        end
    end
end
dlmwrite([output '-history.csv'],trace,',','precision','%.17g');
dlmwrite([output '-motor.csv'],motorCases,',','precision','%.17g');
end
