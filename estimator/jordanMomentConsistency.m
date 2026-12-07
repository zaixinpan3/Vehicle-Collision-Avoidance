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

        function [w,a,omega]=representative(data,D,l,limits,w,a,omega)
            % A nominal cubic root selects the angular coefficients. The two
            % affine rows recover velocity and tangential acceleration using
            % the current fix. All three expressions agree on exact moments.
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
                velocity=l*(rows(2)-2*rows(1));speed=abs(velocity);
                if speed<=0 || speed<limits(1,1)-1e-8 || speed>limits(2,1)+1e-8,continue;end
                rate=l*o;direction=velocity/speed;
                along=real(l^2*(rows(2)-rows(1))*conj(direction));
                if min(along,l*x*speed)<limits(1,2)-1e-8 || max(along,l*x*speed)>limits(2,2)+1e-8 ...
                        || rate/speed<limits(1,3)-1e-8 || rate/speed>limits(2,3)+1e-8,continue;end
                % Check the original equations after physical collinearity.
                bFit=along/(l*speed);
                score=norm(increments+(1-j*bFit)*velocity/l+1i*o*D(1:end-1)-1i*bFit*o*j.*D(2:end));
                if score<best
                    best=score;w=velocity;a=along*direction;omega=rate;
                end
            end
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

        function [bHull,oHull]=project(data,bPrior,oPrior)
            % Direct b cells and reciprocal cells cover both unbounded tails.
            % Multiplication by (1/b)^4 preserves the polynomial inequality.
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
