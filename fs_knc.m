function [map,quality,lowerHinge] = fs_knc(hardpoints)
% Solve rigid 3D closed-loop suspension geometry about the nominal assembly.
% Local left corner: x forward, y outward, z upward. Right side is mirrored.
names=["lower_front","lower_rear","lower_ball","upper_front","upper_rear", ...
    "upper_ball","hub","tierod_outer","tierod_inner","pushrod_lower", ...
    "rocker_pivot","rocker_push","rocker_shock","shock_fixed"];
bins=(-0.065:0.0025:0.065).';
map=[bins,zeros(numel(bins),8)];
quality=zeros(2,2);
lowerHinge=zeros(numel(bins),2);
for axle=1:2
    label=["Front","Rear"];
    h=zeros(3,numel(names));
    for j=1:numel(names)
        selection=strcmp(hardpoints.axle,label(axle)) & strcmp(hardpoints.point,names(j));
        assert(nnz(selection)==1,'Missing or repeated %s/%s hardpoint.',label(axle),names(j));
        h(:,j)=hardpoints{selection,3:5}.';
    end
    assert(all(isfinite(h(:))),'Invalid hardpoint coordinates.');
    mid=find(abs(bins)<1e-12);
    angles=zeros(4,1);
    col=2+4*(axle-1);
    stroke0=norm(h(:,13)-h(:,14));
    for direction=[1 -1]
        q=angles;
        if direction>0, seq=mid:numel(bins); else, seq=mid:-1:1; end
        for j=seq
            for iteration=1:22
                [f,wheel,shock]=constraints(q,h,bins(j));
                if norm(f,inf)<1e-10, break; end
                J=zeros(4,4);
                for k=1:4
                    qq=q; qq(k)=qq(k)+1e-6;
                    J(:,k)=(constraints(qq,h,bins(j))-f)/1e-6;
                end
                assert(rcond(J)>1e-8,'Suspension geometry is singular.');
                step=J\f;
                q=q-step/max(1,norm(step)/0.2);
            end
            quality(axle,1)=max(quality(axle,1),norm(f,inf));
            assert(norm(f,inf)<1e-8,'Suspension failed to close at %.4g m.',bins(j));
            camber=-asin(max(-1,min(1,wheel(3,2))));
            toe=atan2(wheel(2,1),wheel(1,1));
            map(j,col:col+2)=[camber,toe,stroke0-shock];
            lowerHinge(j,axle)=q(1);
        end
    end
    map(:,col+3)=gradient(map(:,col+2),0.0025);
    quality(axle,2)=min(map(:,col+3));
    assert(quality(axle,2)>0.05,'The compression motion ratio must remain positive.');
end
end

function [res,wheel,lShock] = constraints(q,h,bump)
lo=rotation(h(:,1)-h(:,2),q(1));
up=rotation(h(:,4)-h(:,5),q(2));
A=h(:,1)+lo*(h(:,3)-h(:,1));
B=h(:,4)+up*(h(:,6)-h(:,4));
n0=unit(h(:,6)-h(:,3));
n=unit(B-A);
axis=cross(n0,n);
align=eye(3);
if norm(axis)>1e-14
    align=rotation(axis,atan2(norm(axis),dot(n0,n)));
end
wheel=rotation(n,q(3))*align;
hub=A+wheel*(h(:,7)-h(:,3));
tie=A+wheel*(h(:,8)-h(:,3));
push=h(:,1)+lo*(h(:,10)-h(:,1));
bell=rotation([1;0;0],q(4));
rockPush=h(:,11)+bell*(h(:,12)-h(:,11));
rockShock=h(:,11)+bell*(h(:,13)-h(:,11));
lShock=norm(rockShock-h(:,14));
res=[norm(B-A)-norm(h(:,6)-h(:,3));hub(3)-h(3,7)-bump;
     norm(tie-h(:,9))-norm(h(:,8)-h(:,9));
     norm(rockPush-push)-norm(h(:,12)-h(:,10))];
end

function R=rotation(axis,angle)
a=unit(axis);
S=[0 -a(3) a(2);a(3) 0 -a(1);-a(2) a(1) 0];
R=eye(3)+sin(angle)*S+(1-cos(angle))*(S*S);
end

function a=unit(a)
a=a/norm(a);
end
