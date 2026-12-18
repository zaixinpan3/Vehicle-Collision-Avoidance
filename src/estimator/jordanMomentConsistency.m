classdef jordanMomentConsistency
    % Four-moment physical consistency in normalized acceleration and turn rate.
    methods (Static)
        function [n,k]=residualBasis(delta)
            % Coefficients of r = [g,l]*n - i*turn*[g^2,g*l,l^2]*k.
            % Supply consecutive differences for a point, or difference
            % rows to apply the same residual to an entire error shape.
            a=delta(1,:);b=delta(2,:);c=delta(3,:);
            n=[a-b;2*b-3*a];
            k=[b;-3*(b+c);6*c];
        end

        function data=coefficients(z,P)
            inc=diff(complex(z(1,1:4),z(2,1:4))).';
            delta=diff(eye(4),1,1);
            [n,k]=jordanMomentConsistency.residualBasis(eye(3));
            N=n*inc;K=k*inc;
            gram=delta*P(1:4,1:4)*delta.';
            % Columns of Q contain A, B, C in ascending powers of b.
            % Sum the anti-diagonals of each coefficient Gram matrix.
            Q=zeros(5,3);
            for i=1:3
                for j=1:3
                    Q(i+j-1,1)=Q(i+j-1,1)+real(K(i)*conj(K(j)))-real(k(i,:)*gram*k(j,:).');
                end
            end
            for i=1:2
                for j=1:3
                    pair=N(i)*conj(K(j));
                    Q(i+j-1,2)=Q(i+j-1,2)-2*imag(pair-n(i,:)*gram*k(j,:).');
                end
                for j=1:2
                    Q(i+j-1,3)=Q(i+j-1,3)+real(N(i)*conj(N(j)))-real(n(i,:)*gram*n(j,:).');
                end
            end
            % Scale the cell allowance by uncancelled terms as well. Nearly
            % common errors in P can otherwise subtract to a tiny coefficient.
            envelope=abs(inc)*abs(inc).'+abs(delta)*abs(P(1:4,1:4))*abs(delta).';
            sn=sum(abs(n),1);sk=sum(abs(k),1);
            pad=128*eps*[sk*envelope*sk.',2*sn*envelope*sk.',sn*envelope*sn.'];
            data=struct('N',N,'K',K,'quadratic',Q,'allowance',pad);
        end

        function [L,c,dL,dc]=affineRows(b,o,db,do,z,P)
            % Rows for [rho; w/lambda] and the physical hyperplane. The
            % last outputs bound variation over a box, coefficient by
            % coefficient or on the entire supplied moment ellipsoid.
            unit=eye(4);inc=diff(unit);
            % 2(3b-1)-3(2b-1)=1. The two adjusted rows give W1
            % even when either individual coefficient vanishes.
            turn=2*inc(2,:)-inc(1,:);
            H=2*inc(2,:)-3*inc(1,:)+1i*o*(turn-6*b*inc(3,:));
            D1=(b-1)*H+1i*b*o*inc(1,:);
            L=[unit(1,:)-D1;H-1i*o*D1];
            % inc = -delta, so c*z = -r/g for b=l/g and o=g*turn.
            [n,turnRows]=jordanMomentConsistency.residualBasis(inc);
            k=turnRows(1,:)+b*(turnRows(2,:)+b*turnRows(3,:));
            c=n(1,:)+b*n(2,:)-1i*o*k;
            if nargout<=2,return;end
            % Take supports after differencing. In particular a common
            % position error cancels in every one of these rows.
            rows=[turn-6*b*inc(3,:);inc(3,:);H;inc(1,:);D1; ...
                turnRows(2,:)+2*b*turnRows(3,:);n(2,:);k];
            if nargin<6
                bounds=abs(rows);
            else
                guard=128*eps*sum((abs(rows)*abs(P)).*abs(rows),2);
                bounds=abs(rows*(z-z(1)))+sqrt(max(0,real(sum((rows*P).*conj(rows),2)))+guard);
            end
            dz=abs(o)*db+(abs(b)+db)*do;
            eH=do*bounds(1,:)+6*db*(abs(o)+do)*bounds(2,:);
            eD=(abs(b-1)+db)*eH+db*bounds(3,:)+dz*bounds(4,:);
            dL=[eD;eH+(abs(o)+do)*eD+do*bounds(5,:)];
            dk=db*bounds(6,:)+6*db^2*bounds(2,:);
            dc=db*bounds(7,:)+(abs(o)+do)*dk+do*bounds(8,:);
        end

        function [center,shape,gain,feasible]=sectionImage(z,P,L,c,slab,sPad)
            % At slab=sPad=0 this is the exact joint output of the section.
            % With a relaxed slab add |gain|*slab to each marginal radius.
            s=real(c*P*c');r=c*z;
            center=L*z;shape=L*P*L';gain=complex(zeros(2,1));
            feasible=max(0,abs(r)-slab)<=sqrt(max(0,s+sPad));
            if ~feasible || s<=sPad,return;end
            eta=max(0,1-max(0,abs(r)-slab)^2/(s+sPad));
            gain=L*P*c'/s;
            center=center-gain*r;
            residual=L-gain*c;
            shape=eta*(residual*P*residual');
            shape=(shape+shape')/2;
        end

        function [center,radius]=cellDisks(z,P,pair,halfWidth)
            % Each complex disk encloses one output for every compatible
            % parameter in the box. A zero-width box gives the section
            % projection up to numerical padding; an unresolved normal
            % uses the unconditional support. Polynomial tests prune cells.
            [L,c,dL,dc]=jordanMomentConsistency.affineRows(pair(1),pair(2),halfWidth(1),halfWidth(2),z,P);
            padding=128*eps*(1+norm(z)+sqrt(norm(P,1)));
            rowError=dL+padding*(1+sum(abs(L),2)+dL);
            slab=dc+padding*(1+sum(abs(c))+dc);
            center=L*z;
            u=real(diag(L*P*L'));
            uHi=max(0,u)+128*eps*real(diag(abs(L)*abs(P)*abs(L).'));
            radius=rowError+sqrt(uHi);
            s=real(c*P*c');sPad=128*eps*(abs(c)*abs(P)*abs(c).');
            if s<=sPad || ~isfinite(s),return;end
            % Work in the gauge of the first measured moment. This keeps
            % the zero-mass residual independent of a common translation.
            [updated,shape,gain,feasible]=jordanMomentConsistency.sectionImage( ...
                z-z(1),P,L,c,slab,sPad);
            if ~feasible,return;end
            updated(1)=updated(1)+z(1);
            residual=L-gain*c;
            roundoff=128*eps*real(diag(abs(residual)*abs(P)*abs(residual).'));
            conditional=rowError+abs(gain)*slab+sqrt(max(0,real(diag(shape)))+roundoff);
            use=conditional<radius;
            center(use)=updated(use);radius(use)=conditional(use);
        end

        function [a,errorBound]=historyColumn(b,o,width)
            % Integrate the linear interpolant of the signed history chord
            % against the Gamma law. Bound interpolation, tails and the cell.
            persistent nodes weights mass tail1 tail2
            j=(1:4).';
            j2=j.*(j+1);j3=j2.*(j+2);j4=j3.*(j+3);
            variation=width(1)*j2/2+width(2)*(j2-b*j3+b^2*j4/4)/2;
            if o==0 || b==0
                if o==0
                    a=complex(-j+b*j2/2);
                else
                    a=expm1(-j*log1p(1i*o))/(1i*o);
                end
                errorBound=variation+128*eps*(1+abs(a)+abs(b)*j2);
                return
            end
            if isempty(nodes)
                [nodes,weights,mass,tail1,tail2]=coder.const(@jordanMomentConsistency.historyWeights);
            end
            s=nodes-b*nodes.^2/2;
            chord=expm1(-1i*o*s)/(-1i*o);
            a=-weights*chord.';
            boundSlope=max(abs(1-b*nodes(1:end-1)),abs(1-b*nodes(2:end)));
            errorBound=(nodes(2)^2/8)*(mass*(abs(b)+abs(o)*boundSlope.^2).') ...
                +tail1+abs(b)*tail2/2;
            errorBound=errorBound+variation;
            errorBound=errorBound+512*eps*(1+abs(weights)*abs(s.')+abs(b)*j4);
        end

        function [nodes,weights,mass,tail1,tail2]=historyWeights()
            j=(1:4).';
            nodes=linspace(0,40,321);step=nodes(2);
            mass=zeros(4,numel(nodes)-1);weights=zeros(4,numel(nodes));
            for row=1:4
                mass(row,:)=diff(real(gammainc(nodes,row,'lower')));
                moment=row*diff(real(gammainc(nodes,row+1,'lower')));
                right=(moment-nodes(1:end-1).*mass(row,:))/step;
                weights(row,1:end-1)=mass(row,:)-right;
                weights(row,2:end)=weights(row,2:end)+right;
            end
            tail1=j.*real(gammainc(nodes(end),j+1,'upper'));
            tail2=j.*(j+1).*real(gammainc(nodes(end),j+2,'upper'));
        end

        function [center,shape,resolved,compatible]=physicalSection(z,P,H,columnError,wMax)
            % Whiten the complete model and allow for its column error on
            % the entire cell. Unresolved shapes retain the hyperplane bound.
            center=complex(zeros(2,1));shape=complex(zeros(2));resolved=false;compatible=true;
            [C,flag]=chol(P,'lower');
            if flag~=0 || rcond(C)<sqrt(eps),return;end
            [U,R]=qr(C\H,0);
            if rcond(R)<sqrt(eps),return;end
            y=C\z;center=R\(U'*y);
            residual=norm(y-U*(U'*y));
            bound=1+wMax*norm(abs(C\eye(size(C)))*columnError);
            guard=256*eps*(1+norm(y)+bound)/(rcond(C)*rcond(R));
            if ~isfinite(guard),return;end
            resolved=true;compatible=residual<=bound+guard;
            if ~compatible,return;end
            factor=R\eye(2);
            shape=max(0,(bound+guard)^2-max(0,residual-guard)^2)*(factor*factor');
        end

        function model=predictionModel(s,l,limits,omegaMax,rest)
            % The reduced model is evaluated once per admission/update.
            % All positions remain in the gauge of the synchronized fixes.
            [bp,op]=jordanMomentConsistency.prior(l,limits,omegaMax);
            data=jordanMomentConsistency.coefficients(s.z,s.P);
            [~,~,boxes,count]=jordanMomentConsistency.project(data,bp,op,s);
            z=complex(s.z(1,1:4),s.z(2,1:4)).';P=s.P(1:4,1:4);
            origin=z(1);z=z-origin;
            cellTemplate=struct('pair',zeros(2,1),'width',zeros(2,1),'center',complex(zeros(2,1)), ...
                'shape',complex(zeros(2)),'extra',zeros(2,1),'physical',complex(zeros(2,1)), ...
                'gram',complex(zeros(2)),'resolved',false);
            tailSpeed=0;tailAcceleration=0;unresolved=count==0;
            acceleration=max(abs(limits(:,2)));
            wMax=limits(2,1)/l;
            kept=repmat(cellTemplate,1,count);used=0;
            for index=1:count
                box=boxes(:,index);
                if any(~isfinite(box))
                    minB=max([0,box(1),-box(2)]);
                    if minB>0
                        speed=min(limits(2,1),acceleration/(l*minB));
                        upperAcceleration=max(0,limits(2,2))*(box(2)>0);
                        tailSpeed=max(tailSpeed,speed);
                        tailAcceleration=max(tailAcceleration,upperAcceleration);
                    else
                        unresolved=true;
                    end
                    continue
                end
                pair=[mean(box(1:2));mean(box(3:4))];width=[box(2)-box(1);box(4)-box(3)]/2;
                [L,c,dL,dc]=jordanMomentConsistency.affineRows(pair(1),pair(2),width(1),width(2),z,P);
                pad=256*eps*(1+norm(z)+sqrt(norm(P,1)));
                slab=dc+pad*(1+sum(abs(c))+dc);
                sPad=128*eps*(abs(c)*abs(P)*abs(c).');
                [center,shape,gain,ok]=jordanMomentConsistency.sectionImage(z,P,L,c,slab,sPad);
                if ~all(isfinite([L(:);c(:);dL(:);dc(:);slab;sPad]))
                    unresolved=true;continue
                end
                if ~ok,continue;end
                extra=dL+abs(gain)*slab+pad*(1+sum(abs(L),2)+dL);
                % Eliminate velocity first. The cell projection and radar
                % must meet, including slab and parameter variation.
                fix=complex(s.fix(1),s.fix(2))-origin;
                guard=pad+256*eps*(abs(origin)+abs(fix)+s.fixRadius);
                if abs(center(1)-fix)>sqrt(max(0,real(shape(1,1))))+extra(1)+s.fixRadius+guard
                    continue
                end
                [a,da]=jordanMomentConsistency.historyColumn(pair(1),pair(2),width);
                if ~all(isfinite([a;da;extra;shape(:);center]))
                    unresolved=true;continue
                end
                [physical,gram,resolved,ok]=jordanMomentConsistency.physicalSection( ...
                    z,P,[ones(4,1),a],da,wMax);
                if ~ok,continue;end
                if resolved && abs(physical(1)-fix)>sqrt(max(0,real(gram(1,1))))+s.fixRadius+guard
                    continue
                end
                cell=struct('pair',pair,'width',width,'center',center,'shape',shape, ...
                    'extra',extra,'physical',physical,'gram',gram,'resolved',resolved);
                used=used+1;kept(used)=cell;
            end
            if used==0 && ~rest && tailSpeed==0,unresolved=true;end
            model=struct('origin',origin,'fix',complex(s.fix(1),s.fix(2)), ...
                'fixRadius',s.fixRadius,'bandwidth',l,'speed',limits(2,1), ...
                'acceleration',acceleration,'rest',rest,'unresolved',unresolved, ...
                'tailSpeed',tailSpeed,'tailAcceleration',tailAcceleration,'cells',kept(1:used));
        end

        function radius=forecastRadius(model,time,nominal)
            % Common-center bound including position uncertainty. An absorbed
            % hypothesis adds zero travel. An unbounded cell keeps its prior.
            time=reshape(time,1,[]);tau=model.bandwidth*time;
            fixDistance=abs(model.fix-nominal)+model.fixRadius;
            radius=zeros(size(time));
            if model.rest,radius=fixDistance;end
            if model.tailSpeed>0
                radius=fixDistance+model.tailSpeed*time+model.tailAcceleration*time.^2/2;
            end
            if model.unresolved
                radius=fixDistance+model.speed*time+model.acceleration*time.^2/2;
            end
            for index=1:numel(model.cells)
                cell=model.cells(index);b=cell.pair(1);o=cell.pair(2);
                duration=tau;if b<0,duration=min(duration,-1/b);end
                S=duration.*(1+b*duration/2);D=complex(S);
                if o~=0,D=expm1(1i*o*S)/(1i*o);end
                variation=(tau.^2*cell.width(1)+S.^2*cell.width(2))/2;
                row=[ones(numel(D),1),D.'];
                project=@(center,shape) abs(model.origin+(row*center).'-nominal) ...
                    +sqrt(max(0,real(sum((row*shape).*conj(row),2))).' ...
                    +128*eps*sum((abs(row)*abs(shape)).*abs(row),2).');
                local=project(cell.center,cell.shape)+cell.extra(1)+abs(D)*cell.extra(2);
                if cell.resolved
                    local=min(local,project(cell.physical,cell.gram));
                    % Split velocity into the part explained by position
                    % and its orthogonal remainder. Recenter the former
                    % on the fix without conditioning on a point estimate.
                    S=cell.gram;
                    a=real(S(1,1));
                    if a>sqrt(eps)*max(realmin,norm(S,1))
                        gain=S(2,1)/a;
                        rowW=[-gain,1];
                        guard=256*eps*(abs(rowW)*abs(S)*abs(rowW).');
                        spread=sqrt(max(0,real(rowW*S*rowW'))+guard);
                        velocity=cell.physical(2)+gain*(model.fix-model.origin-cell.physical(1));
                        radar=abs(model.fix+D*velocity-nominal)+abs(1+D*gain)*model.fixRadius ...
                            +abs(D)*spread;
                        radar=radar+256*eps*(1+abs(model.fix)+abs(D).*(abs(cell.physical(2)) ...
                            +abs(gain)*(abs(model.fix)+abs(model.origin)+abs(cell.physical(1)))));
                        if all(isfinite(radar)),local=min(local,radar);end
                    end
                end
                local=local+variation*(model.speed/model.bandwidth);
                bad=~isfinite(local);
                local(bad)=fixDistance(bad)+model.speed*time(bad)+model.acceleration*time(bad).^2/2;
                radius=max(radius,local);
            end
            radius=radius+256*eps*(1+abs(nominal)+abs(model.origin)+radius);
        end

        function lower=forecastLower(model,time,normal)
            % Absolute center projection on complex unit normals. Rows are
            % motion cells, columns are paired times and directions.
            time=reshape(time,1,[]);normal=reshape(normal,1,[]);
            lower=-inf(size(time+normal));
            cells=model.cells;
            if model.unresolved || model.tailSpeed>0 || isempty(cells) || ~all([cells.resolved])
                return % The ordinary enclosure remains available.
            end
            pair=[cells.pair].';width=[cells.width].';
            tau=model.bandwidth*time;
            stop=inf(size(pair,1),1);braking=pair(:,1)<0;
            stop(braking)=-1./pair(braking,1);
            duration=min(tau,stop);
            arc=duration.*(1+pair(:,1).*duration/2);
            omega=pair(:,2);turn=omega~=0;
            D=complex(arc);
            if any(turn)
                D(turn,:)=expm1(1i*omega(turn).*arc(turn,:))./(1i*omega(turn));
            end
            variation=(width(:,1).*tau.^2+width(:,2).*arc.^2)*(model.speed/(2*model.bandwidth));
            center=[cells.physical].';gram=reshape([cells.gram],4,[]).';
            variance=real(gram(:,1));
            if any(variance<=sqrt(eps)*max(realmin,max(abs(gram),[],2))),return;end
            gain=gram(:,2)./variance;
            residual=real(gram(:,4))-variance.*abs(gain).^2;
            scale=abs(gram(:,4))+variance.*abs(gain).^2;
            sigma=sqrt(max(0,residual)+256*eps*scale);
            meanPosition=model.origin+center(:,1);
            p=meanPosition+D.*center(:,2);
            c=1+D.*gain;
            a=abs(c).*sqrt(variance);b=abs(D).*sigma;
            % Project the radar disk after pulling the normal back by c.
            % Work in the units of the projected displacement a*x. Only
            % the near edge can exclude the unconstrained minimum when
            % centered, but either edge may bind for an off-center fix.
            offset=real(conj(normal).*c.*(model.fix-meanPosition));
            radius=abs(c).*model.fixRadius;
            guard=256*eps*(1+abs(p)+abs(D.*center(:,2))+abs(meanPosition) ...
                +(1+abs(D.*gain)).*(abs(model.fix)+abs(meanPosition)+model.fixRadius+sqrt(variance)));
            lo=max(-a,offset-radius-guard);
            hi=min(a,offset+radius+guard);
            x=-a./max(realmin,hypot(a,b));
            x=min(hi./max(a,realmin),max(lo./max(a,realmin),x));
            value=real(conj(normal).*p)+a.*x-b.*sqrt(max(0,1-x.^2))-variation-guard;
            value(lo>hi | ~isfinite(value) | (a>0 & a<realmin))=-Inf;
            lower=min(value,[],1);
            if model.rest
                lower=min(lower,real(conj(normal).*model.fix)-model.fixRadius);
            end
            lower(abs(abs(normal)-1)>128*eps | ~isfinite(normal))=-Inf;
        end

        function hull=quadraticHull(A,B,C,lo,hi)
            % Hull of the solution of A*o^2+B*o+C <= 0 on a closed interval.
            % A concave quadratic may have two compatible tails.
            hull=[Inf;-Inf];
            if hi<lo,return;end
            if A==0
                if B>0
                    hi=min(hi,-C/B);
                elseif B<0
                    lo=max(lo,-C/B);
                elseif C>0
                    return
                end
                if lo<=hi,hull=[lo;hi];end
                return
            end
            disc=B^2-4*A*C;
            tol=32*eps*(B^2+abs(4*A*C));
            if disc < -tol
                if A<0,hull=[lo;hi];end
                return
            end
            if A<0 && disc<=tol,hull=[lo;hi];return;end
            root=sqrt(max(0,disc));
            if B<0,root=-root;end
            q=-(B+root)/2;
            if q==0
                r1=0;r2=0;
            else
                r1=min(q/A,C/q);r2=max(q/A,C/q);
            end
            pad=64*eps(max([1,abs(lo),abs(hi)]));
            if A>0
                lo=max(lo,r1-pad);hi=min(hi,r2+pad);
            elseif hi<r2-pad
                hi=min(hi,r1+pad);
            elseif lo>r1+pad
                lo=max(lo,r2-pad);
            end
            if lo<=hi,hull=[lo;hi];end
        end

        function interval=pairTurns(d,gram,envelope,fixRadius,x,r,reciprocal,prior)
            % r12/g = (n-i*o*t)*[fix-z1; z1-z2; z2-z3] at o=k*g.
            % In a reciprocal cell multiply both sides by (1/b)^2.
            if reciprocal
                n=[x*x-2*x,x-x*x,0];t=[0,x*x-2*x,2-2*x];
                dn=[2*x-2,1-2*x,0];dt=[0,2*x-2,-2];
                ddn=[1,1,0];ddt=[0,1,0];
            else
                n=[1-2*x,x-1,0];t=[0,1-2*x,2*x*(x-1)];
                dn=[-2,1,0];dt=[0,-2,4*x-2];
                ddn=zeros(1,3);ddt=[0,0,2];
            end
            % Cover coefficient variation on the ideal differences. The
            % midpoint row support is convex in o, so use both endpoints.
            o=max(abs(prior));
            variation=r*(abs(dn)+r*ddn+o*(abs(dt)+r*ddt))*envelope;
            row=n-1i*prior*t;
            support=max(real(sum((row*gram).*conj(row),2)));
            scale=1+(abs(n)+o*abs(t))*envelope+variation;
            pad=512*eps*scale^2;
            bound=sqrt(max(0,support)+pad)+abs(n(1))*fixRadius+variation;
            a=n*d;c=-1i*(t*d);
            interval=prior;
            if isfinite(bound) && isfinite(pad) && isfinite(a) && isfinite(c)
                interval=jordanMomentConsistency.quadraticHull(abs(c)^2, ...
                    2*real(conj(a)*c),abs(a)^2-bound^2-pad,prior(1),prior(2));
            end
        end

        function [bHull,oHull,cells,countCells]=project(data,bPrior,oPrior,s)
            % Direct b cells and reciprocal cells cover both unbounded tails.
            % Multiplication by (1/b)^4 preserves the polynomial inequality.
            cells=zeros(4,48);countCells=0;
            if nargin>3
                % Retain joint moment uncertainty. No independence between
                % the current fix and the filter history is required.
                z=complex(s.z(1,1:3),s.z(2,1:3)).';
                d=-diff([complex(s.fix(1),s.fix(2));z]);
                D=[-1 0 0;1 -1 0;0 1 -1];
                gram=D*s.P(1:3,1:3)*D.';
                envelope=abs(d)+abs(D)*sqrt(max(0,real(diag(s.P(1:3,1:3)))))+[s.fixRadius;0;0];
            end
            Q=data.quadratic;bHull=[Inf;-Inf];oHull=[Inf;-Inf];
            for chart=1:3
                coeff=Q;
                if chart==1
                    lo=max(-1,bPrior(1));hi=min(1,bPrior(2));
                elseif chart==2
                    if bPrior(2)<=1,continue;end
                    lo=1/bPrior(2);hi=1/max(1,bPrior(1));coeff=flipud(Q);
                else
                    if bPrior(1)>=-1,continue;end
                    lo=1/min(-1,bPrior(2));hi=1/bPrior(1);coeff=flipud(Q);
                end
                if lo>hi,continue;end
                count=8;if lo==hi,count=1;end
                for j=1:count
                    left=lo+(hi-lo)*(j-1)/count;right=lo+(hi-lo)*j/count;
                    if j==count,right=hi;end
                    x=(left+right)/2;r=(right-left)/2;
                    % Horner evaluation over the whole closed cell with an
                    % absolute radius for each of the three coefficients.
                    center=coeff(5,:);spread=zeros(1,3);
                    for i=4:-1:1
                        spread=(abs(x)+r)*spread+r*abs(center);
                        center=x*center+coeff(i,:);
                    end
                    spread=spread+data.allowance+128*eps*(sum(abs(coeff),1)+1);
                    lower=center-spread;upper=center+spread;
                    neg=jordanMomentConsistency.quadraticHull(lower(1),upper(2),lower(3),oPrior(1),min(0,oPrior(2)));
                    pos=jordanMomentConsistency.quadraticHull(lower(1),lower(2),lower(3),max(0,oPrior(1)),oPrior(2));
                    if nargin>3
                        if neg(1)<=neg(2)
                            neg=jordanMomentConsistency.pairTurns(d,gram,envelope,s.fixRadius,x,r,chart~=1,neg);
                        end
                        if pos(1)<=pos(2)
                            pos=jordanMomentConsistency.pairTurns(d,gram,envelope,s.fixRadius,x,r,chart~=1,pos);
                        end
                    end
                    rates=[min(neg(1),pos(1));max(neg(2),pos(2))];
                    if rates(1)>rates(2),continue;end
                    if chart~=1
                        a=1/right;b=1/left;
                        if chart==3 && right==0,a=-Inf;end
                        left=a;right=b;
                    end
                    sections=[neg,pos];
                    for side=1:2
                        if sections(1,side)<=sections(2,side)
                            countCells=countCells+1;
                            cells(:,countCells)=[left;right;sections(:,side)];
                        end
                    end
                    bHull=[min(bHull(1),left);max(bHull(2),right)];
                    oHull=[min(oHull(1),rates(1));max(oHull(2),rates(2))];
                end
            end
        end

        function interval=intersect(prior,candidate)
            scale=max([1;abs(prior(isfinite(prior)));abs(candidate(isfinite(candidate)))]);
            pad=64*eps(scale);
            interval=[max(prior(1),candidate(1)-pad);min(prior(2),candidate(2)+pad)];
            if ~(interval(1)<=interval(2)),interval=prior;end
        end

        function interval=product(x,y)
            if all(x==0) || all(y==0),interval=[0;0];return;end
            ends=x*y.';
            ends(isnan(ends))=0; % A zero endpoint times an unbounded endpoint.
            interval=[min(ends(:));max(ends(:))];
        end

        function [b,o]=prior(l,limits,omegaMax)
            speed=limits(:,1);acc=limits(:,2);
            if speed(2)<=0,b=[-Inf;Inf];o=[0;0];return;end
            b=jordanMomentConsistency.product(acc,[1/speed(2);1/max(0,speed(1))])/l;
            turn=jordanMomentConsistency.product(limits(:,3),speed);
            o=[max(-omegaMax,turn(1));min(omegaMax,turn(2))]/l;
        end
    end
end
