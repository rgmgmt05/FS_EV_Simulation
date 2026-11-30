function c=lite_octave_config(root,profile,initialSpeed)
% Portable CI uses the pinned K&C export for table-based suspension.
p=parameters(fullfile(root,'config','parameters.csv'));
fid=fopen(fullfile(root,'config','profiles.csv'),'r');
assert(fid>=0,'missing profiles.csv'); cleanup=onCleanup(@() fclose(fid));
rows=textscan(fid,'%s%f%f%f%f%f','HeaderLines',1,'Delimiter',',');
id=strcmp(rows{1},profile); assert(nnz(id)==1,'unknown profile');
variants=cell2mat(rows(2:end));
c.p=p; c.variant=variants(id,:);
c.knc=kncTable(fullfile(root,'tests','fixtures','synthetic','knc.csv'));
c.tireMap=dlmread(fullfile(root,'config','tire-example.csv'),',',1,0);
c.motorMap=dlmread(fullfile(root,'config','motor-efficiency-example.csv'),',',1,0);
bound=p.torqueMax*p.gearRatio*p.chainRatio/(p.gearEta*p.chainEta);
slopes=[p.lsdVisc,(p.lsdPre+max(p.lsdDrive,p.lsdCoast)*bound)/p.lsdSmooth, ...
    0.5*bound*(p.lsdTBR-1)/(p.lsdTBR+1)/p.lsdSmooth];
limit=min(.001,1.8*p.sideJ/(2*slopes(c.variant(1))+p.shaftC));
c.step=.001/max(1,ceil(.001/limit));
c.initial=zeros(34,1);
c.initial(7)=initialSpeed;
c.initial(21:24)=c.initial(7)/p.radius;
c.initial(31:32)=c.initial(7)/p.radius;
c.initial(25)=p.socStart;
c.initial(27:29)=25;
end

function p=parameters(filename)
fid=fopen(filename,'r');assert(fid>=0,'missing vehicle parameters');
cleaner=onCleanup(@() fclose(fid));fgetl(fid);
p=struct;
while true
    line=fgetl(fid);
    if ~ischar(line),break;end
    parts=strsplit(line,',');
    if numel(parts)>=2
        v=str2double(parts{2});
        assert(isfinite(v),'nonfinite parameter input');
        p.(strtrim(parts{1}))=v;
    end
end
end

function [knc,neutral]=kncTable(filename)
fid=fopen(filename,'r');assert(fid>=0,'missing pinned KNC fixture');
cleaner=onCleanup(@() fclose(fid));
table=textscan(fid,'%s%f%f%f%f%f','HeaderLines',1,'Delimiter',',');
labels=table{1};
f=find(strcmp(labels,'Front'));
b=find(strcmp(labels,'Rear'));
assert(numel(f)==53 && numel(b)==53,'pinned KNC length changed');
z=table{2}(f);
assert(max(abs(z-table{2}(b)))<1e-12,'front/rear bump alignment');
front=[table{3}(f),table{4}(f),table{5}(f)];
rear=[table{3}(b),table{4}(b),table{5}(b)];
knc=[z front gradient(front(:,3),z(2)-z(1)) ...
    rear gradient(rear(:,3),z(2)-z(1))];
neutral=find(abs(z)<1e-12);
end
