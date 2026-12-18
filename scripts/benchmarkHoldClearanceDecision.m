function results=benchmarkHoldClearanceDecision()
% Compare a positive threshold query and exact signed loss on the same rectangles.
% Times cover both endpoint geometry and the query, in ms per batch.
    root=fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'src','controller'));
    stream=RandStream('mt19937ar','Seed',20261204);
    count=256;
    first=1:2:2*count;
    shape=[2.4;.95;.12;-.05];
    x=zeros(3,2*count);
    q=zeros(11,2*count);
    q(8:11,:)=repmat(shape,1,2*count);
    angle=2*pi*rand(stream,1,count);
    radius=2+5*rand(stream,1,count);
    x(:,first)=[radius.*cos(angle);radius.*sin(angle);2*pi*rand(stream,1,count)];
    x(:,first+1)=x(:,first)+[.5*randn(stream,2,count);.1*randn(stream,1,count)];
    q(3,first)=2*pi*rand(stream,1,count);
    q(3,first+1)=q(3,first)+.1*randn(stream,1,count);
    threshold=.1+.2*rand(stream,1,count);
    loss=localLoss(x,q,shape,first,threshold);
    clearHolds=loss==0;
    results=table(["mixed";"zeroDeficit"],[count;nnz(clearHolds)], ...
        'VariableNames',{'population','holds'});
    durations=zeros(2,3);
    for group=1:2
        keep=(group==1) | clearHolds;
        indices=first(keep);
        tau=threshold(keep);
        full=@()localLoss(x,q,shape,indices,tau);
        decision=@()localDecision(x,q,shape,indices,tau);
        selective=@()localSelectiveLoss(x,q,shape,indices,tau);
        assert(isequal(decision(),clearHolds(keep)) && ...
            max(abs(selective()-loss(keep)))<1e-12);
        queries={full,decision,selective};
        seconds=zeros(35,3);
        for repeat=1:size(seconds,1)
            for query=circshift(1:3,mod(repeat,3))
                fn=queries{query};
                start=tic;fn();seconds(repeat,query)=toc(start);
            end
        end
        durations(group,:)=1000*median(seconds);
    end
    results=[results,array2table(durations,'VariableNames', ...
        {'exactLossMs','thresholdOnlyMs','thresholdThenExactLossMs'})];
end

function loss=localLoss(x,q,shape,indices,tau)
    gap=predictiveSafetyGeometry.sweptRectangleBatch(x,q,shape,indices);
    loss=max(0,tau-gap);
end

function loss=localSelectiveLoss(x,q,shape,indices,tau)
    unresolved=~localDecision(x,q,shape,indices,tau);
    loss=zeros(size(indices));
    if any(unresolved)
        loss(unresolved)=localLoss(x,q,shape,indices(unresolved),tau(unresolved));
    end
end

function passed=localDecision(x,q,shape,indices,tau)
    dx=zeros(32,numel(indices));dy=dx;
    for endpoint=0:1
        k=indices+endpoint;
        [ex,ey]=localCorners(x(3,k),shape);
        [tx,ty]=localCorners(q(3,k),q(8:11,k));
        rows=16*endpoint+(1:16);
        dx(rows,:)=x(1,k)-q(1,k)+repmat(ex,4,1)-repelem(tx,4,1);
        dy(rows,:)=x(2,k)-q(2,k)+repmat(ey,4,1)-repelem(ty,4,1);
    end
    rowNorm=hypot(dx,dy);
    center=atan2(dy,dx);
    anchor=center(1,:);
    angle=mod(center-anchor+pi,2*pi)-pi;
    halfWidth=acos(min(1,tau./max(rowNorm,realmin)));
    lo=max(angle-halfWidth,[],1);hi=min(angle+halfWidth,[],1);
    witness=anchor+(lo+hi)/2;
    passed=all(rowNorm>=tau,1) & lo<=hi & all(dx.*cos(witness)+dy.*sin(witness)>=tau,1);
end

function [x,y]=localCorners(heading,shape)
    u=shape(3,:)+[-1;1;1;-1].*shape(1,:);
    v=shape(4,:)+[-1;-1;1;1].*shape(2,:);
    co=cos(heading);si=sin(heading);
    x=u.*co-v.*si;
    y=u.*si+v.*co;
end
