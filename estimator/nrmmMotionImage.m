function image=nrmmMotionImage(family,startTime,endTime,anglePadding)
%nrmmMotionImage Enclose forward displacement and course for constant-NRMM parameters.
    if nargin<4,anglePadding=0;end
    assert(all(endTime>=startTime),'nrmmConstantMotionFamily:timeOrder','Expected a forward interval.');
    lo=family.lower;hi=family.upper;cells=size(lo,2);times=numel(endTime);
    if times>1
        lo=repmat(lo,1,times);hi=repmat(hi,1,times);
        endTime=repelem(reshape(endTime,1,[]),cells);
    end
    t0=startTime-family.epochTime;t1=endTime-family.epochTime;
    assert(t0>=0,'nrmmMotionImage:beforeRoot','Prediction starts at the current root or later.');
    s0lo=localArc(lo(1,:),lo(2,:),t0);s0hi=localArc(hi(1,:),hi(2,:),t0);
    dslo=localArc(lo(1,:),lo(2,:),t1)-s0lo;
    dshi=localArc(hi(1,:),hi(2,:),t1)-s0hi;
    [turnLo,turnHi]=localProduct(lo(3,:),hi(3,:),dslo/2,dshi/2);
    far=max(abs(turnLo),abs(turnHi));near=max(0,max(turnLo,-turnHi));
    sincLo=-ones(size(far));sincHi=ones(size(far));inside=far<=pi;
    sincLo(inside)=localSinc(far(inside));sincHi(inside)=localSinc(near(inside));
    [lengthLo,lengthHi]=localProduct(dslo,dshi,sincLo,sincHi);
    [phaseLo,phaseHi]=localProduct(lo(3,:),hi(3,:),s0lo+dslo/2,s0hi+dshi/2);
    angleLo=lo(4,:)+phaseLo-anglePadding;angleHi=hi(4,:)+phaseHi+anglePadding;
    [cosLo,cosHi]=localCos(angleLo,angleHi);[sinLo,sinHi]=localCos(angleLo-pi/2,angleHi-pi/2);
    [xl,xh]=localProduct(lengthLo,lengthHi,cosLo,cosHi);
    [yl,yh]=localProduct(lengthLo,lengthHi,sinLo,sinHi);
    [phaseLo,phaseHi]=localProduct(lo(3,:),hi(3,:),s0lo+dslo,s0hi+dshi);
    image=struct('lower',[xl;yl],'upper',[xh;yh], ...
        'courseLower',lo(4,:)+phaseLo-anglePadding, ...
        'courseUpper',hi(4,:)+phaseHi+anglePadding, ...
        'curvatureLower',lo(3,:),'curvatureUpper',hi(3,:));
    guard=512*eps(max(1,max(abs([image.lower;image.upper]),[],1)));
    image.lower=image.lower-guard;image.upper=image.upper+guard;
end

function arc=localArc(speed,acceleration,time)
    duration=time+zeros(size(speed));braking=acceleration<0;
    duration(braking)=min(duration(braking),-speed(braking)./acceleration(braking));
    arc=speed.*duration+acceleration.*duration.^2/2;
end

function value=localSinc(angle)
    value=ones(size(angle));nonzero=angle~=0;value(nonzero)=sin(angle(nonzero))./angle(nonzero);
end

function [lo,hi]=localProduct(al,ah,bl,bh)
    products=[al.*bl;al.*bh;ah.*bl;ah.*bh];lo=min(products,[],1);hi=max(products,[],1);
end

function [lo,hi]=localCos(a,b)
    lo=min(cos(a),cos(b));hi=max(cos(a),cos(b));
    hi(ceil(a/(2*pi))<=floor(b/(2*pi)))=1;
    lo(ceil((a-pi)/(2*pi))<=floor((b-pi)/(2*pi)))=-1;
end
