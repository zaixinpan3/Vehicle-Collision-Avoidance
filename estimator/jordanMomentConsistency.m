classdef jordanMomentConsistency
    % Four-moment physical consistency in normalized acceleration and turn rate.
    methods (Static)
        function data=coefficients(z,P)
            inc=diff(complex(z(1,1:4),z(2,1:4))).';
            delta=diff(eye(4),1,1);
            n=[1,-1,0;-3,2,0];
            k=[0,1,0;0,-3,-3;0,0,6];
            N=n*inc;K=k*inc;
            gram=delta*P(1:4,1:4)*delta.';
            % Columns of Q contain A, B, C in ascending powers of b.
            % Sum the anti-diagonals of each coefficient Gram matrix.
            Q=zeros(5,3);
            for i=1:3
                for j=1:3
                    Q(i+j-1,1)=Q(i+j-1,1)+real(K(i)*conj(K(j)))-k(i,:)*gram*k(j,:).';
                end
            end
            cubic=zeros(4,1);
            for i=1:2
                for j=1:3
                    pair=N(i)*conj(K(j));
                    Q(i+j-1,2)=Q(i+j-1,2)-2*imag(pair);
                    cubic(i+j-1)=cubic(i+j-1)+real(pair);
                end
                for j=1:2
                    Q(i+j-1,3)=Q(i+j-1,3)+real(N(i)*conj(N(j)))-n(i,:)*gram*n(j,:).';
                end
            end
            % Scale the cell allowance by uncancelled terms as well. Nearly
            % common errors in P can otherwise subtract to a tiny coefficient.
            envelope=abs(inc)*abs(inc).'+abs(delta)*abs(P(1:4,1:4))*abs(delta).';
            sn=sum(abs(n),1);sk=sum(abs(k),1);
            pad=128*eps*[sk*envelope*sk.',2*sn*envelope*sk.',sn*envelope*sn.'];
            data=struct('N',N,'K',K,'quadratic',Q,'cubic',cubic,'allowance',pad);
        end

        function [w,a,omega,position]=representative(data,D,l,limits,w,a,omega,fix,radius,P,moments)
            % Rank admissible roots using the independent position observation.
            % A more precise external fix can supply the radar-aided representative.
            position=fix;
            if ~any(data.cubic~=0),return;end
            candidates=roots(flipud(data.cubic));
            j=(1:numel(D)-1).';increments=[D(1);diff(D(1:end-1))];
            best=Inf;
            for k=1:numel(candidates)
                x=real(candidates(k));
                if ~isfinite(x) || abs(imag(candidates(k)))>1e-8*(1+abs(x)),continue;end
                K=polyval(flipud(data.K),x);
                if abs(K)<=eps*sum(abs(data.K).*[1;abs(x);x^2]),continue;end
                o=imag(polyval(flipud(data.N),x)/K);
                rows=increments+1i*o*D(1:end-1)-1i*x*o*j.*D(2:end);
                [decoder,normal]=jordanMomentConsistency.affineRows(x,o,0,0);
                relative=moments-moments(1);
                decoded=decoder*relative;
                shape=decoder*P*decoder';
                normalPad=128*eps*(abs(normal)*abs(P)*abs(normal).');
                if real(normal*P*normal')>normalPad
                    [updated,section,~,ok]=jordanMomentConsistency.sectionImage( ...
                        relative,P,decoder,normal,0,normalPad);
                    if ok,decoded=updated;shape=section;end
                end
                predicted=moments(1)+decoded(1);
                positionSupport=sqrt(max(0,real(shape(1,1))));
                tolerance=128*eps*(1+norm(moments));
                if positionSupport<=radius+tolerance && abs(predicted-fix)<=radius+tolerance
                    velocity=l*decoded(2);along=l*x*abs(velocity);
                else
                    predicted=fix;velocity=l*(rows(2)-2*rows(1));
                    along=real(l^2*(rows(2)-rows(1))*exp(-1i*angle(velocity)));
                end
                speed=abs(velocity);
                if speed<=0 || speed<limits(1,1)-1e-8 || speed>limits(2,1)+1e-8,continue;end
                rate=l*o;direction=velocity/speed;
                if min(along,l*x*speed)<limits(1,2)-1e-8 || max(along,l*x*speed)>limits(2,2)+1e-8 ...
                        || rate/speed<limits(1,3)-1e-8 || rate/speed>limits(2,3)+1e-8,continue;end
                % Check the original equations after physical collinearity.
                bFit=along/(l*speed);
                score=norm(increments+(1-j*bFit)*velocity/l+1i*o*D(1:end-1)-1i*bFit*o*j.*D(2:end));
                if score<best
                    best=score;w=velocity;a=along*direction;omega=rate;position=predicted;
                end
            end
        end

        function [L,c,dL,dc]=affineRows(b,o,db,do)
            % Rows for [rho; w/lambda] and the physical hyperplane. The
            % last outputs bound coefficient variation over a whole box.
            unit=eye(4);X=unit(2:4,:)-unit(1,:);
            inc=diff(unit);a=2*b-1;h=3*b-1;den=a*a+h*h;
            Y2=inc(1,:)+1i*(o*X(1,:)-2*b*o*X(2,:));
            Y3=inc(2,:)+1i*(o*X(2,:)-3*b*o*X(3,:));
            H=(a*Y2+h*Y3)/den;
            D1=(b-1)*H+1i*b*o*X(1,:);
            L=[unit(1,:)-D1;H-1i*o*D1];
            n=(1-3*b)*inc(1,:)-(1-2*b)*inc(2,:);
            k=(1-3*b)*inc(2,:)-3*b*(1-2*b)*inc(3,:);
            c=n-1i*o*k;
            if nargout<=2,return;end
            dz=abs(o)*db+(abs(b)+db)*do;
            e2=do*abs(X(1,:))+2*dz*abs(X(2,:));
            e3=do*abs(X(2,:))+3*dz*abs(X(3,:));
            denMin=1/13+13*max(0,abs(b-5/13)-db)^2;
            eH=((abs(a)+2*db)*e2+2*db*abs(Y2)+(abs(h)+3*db)*e3 ...
                +3*db*abs(Y3)+abs(H)*db*(abs(26*b-10)+13*db))/denMin;
            eD=(abs(b-1)+db)*eH+db*abs(H)+dz*abs(X(1,:));
            dL=[eD;eH+(abs(o)+do)*eD+do*abs(D1)];
            dk=db*abs(-3*inc(2,:)+(12*b-3)*inc(3,:))+6*db^2*abs(inc(3,:));
            dc=db*abs(-3*inc(1,:)+2*inc(2,:))+(abs(o)+do)*dk+do*abs(k);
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
            [L,c,dL,dc]=jordanMomentConsistency.affineRows(pair(1),pair(2),halfWidth(1),halfWidth(2));
            D=eye(4)-[ones(4,1),zeros(4,3)];
            scale=real(abs(D)*abs(P)*abs(D).');
            offsets=abs(z-z(1))+sqrt(max(0,diag(D*P*D.'))+64*eps*diag(scale));
            padding=128*eps*(1+norm(z)+sqrt(norm(P,1)));
            rowError=dL*offsets+padding*(1+sum(abs(L)+dL,2));
            slab=dc*offsets+padding*(1+sum(abs(c)+dc));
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

        function [bHull,oHull,cells,countCells]=project(data,bPrior,oPrior)
            % Direct b cells and reciprocal cells cover both unbounded tails.
            % Multiplication by (1/b)^4 preserves the polynomial inequality.
            cells=zeros(4,48);countCells=0;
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
