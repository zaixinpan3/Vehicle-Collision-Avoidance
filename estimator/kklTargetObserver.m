classdef kklTargetObserver
    % Three exponential position moments, expressed in a common planar gauge.
    methods (Static)
        function track=initialize(position,radius,design)
            poles=design.poles;
            d=design.domain;
            track=struct('z',repmat(position,1,3),'radius', ...
                radius+d.speedMaximum./poles+d.scalarAccelerationMaximum./poles.^2, ...
                'age',0,'latentSpeed',[-Inf;d.speedMaximum],'fix',position,'fixRadius',radius,'signedSpeed',0);
        end

        function state=transport(state,R,shift,origin,travel,chord)
            state.radius=state.radius+travel+chord*vecnorm(state.z-origin);
            state.fixRadius=state.fixRadius+travel+chord*norm(state.fix-origin);
            state.z=R*state.z+shift;
            state.fix=R*state.fix+shift;
        end

        function state=advance(state,position,radius,h,design)
            % Exact exponential flow for a linear interpolant. The chord
            % error of a trajectory with Lipschitz velocity is <= a*h^2/8,
            % including a hold crossing an absorbing stop.
            if isempty(position)
                position=state.fix;
                radius=state.fixRadius+h*design.domain.speedMaximum;
            end
            if h>0
                x=h*design.poles;
                mass=-expm1(-x);
                right=1-mass./x;
                left=mass-right;
                state.z=state.z+(state.fix-state.z).*mass+(position-state.fix).*right;
                state.radius=exp(-x).*state.radius+left*state.fixRadius+right*radius ...
                    +mass*(design.domain.accelerationNormBound*h^2/8);
            end
            % Already-absorbed targets may have unbounded negative clock age.
            % Once motion is resolved the physical velocity set also gives
            % a finite lower bound on this continuously propagated clock.
            state.latentSpeed=state.latentSpeed+h*design.domain.scalarAccelerationMaximum*[-1;1];
            state.latentSpeed(2)=min(state.latentSpeed(2),design.domain.speedMaximum);
            state.age=state.age+h;
            state.fix=position;
            state.fixRadius=radius;
        end

        function [possible,defect]=compatible(state,rho,nu,d,A,k,design)
            % Outer membership test for a particular physical preimage. A
            % weighted chord interpolant has a bounded integration defect,
            % independent of the nominal decoder. Work in the state's gauge.
            l=design.poles;
            u=linspace(0,24,97).';du=u(2);
            t=u./l;
            if A<0
                active=max(0,t-max(0,nu/A));
            elseif A>0
                active=min(t,max(0,nu/A));
            else
                active=t;
            end
            s=active.*(max(0,nu)-A*active/2);
            chord=kklTargetObserver.chord(s,k);
            mass=-expm1(-du);
            right=1-mass/du;
            weight=exp(-u(1:end-1));
            moment=weight.'*((mass-right)*chord(1:end-1,:)+right*chord(2:end,:)) ...
                +exp(-u(end))*chord(end,:);
            speed=max(0,nu-A*t);
            acceleration=abs(A)+abs(k)*max(speed(1:end-1,:),speed(2:end,:)).^2;
            defect=mass*(weight.'*acceleration).*(du./l).^2/8 ...
                +exp(-u(end))*(speed(end,:)./l+abs(A)./l.^2);
            mapped=complex(rho(1),rho(2))-complex(d(1),d(2))*moment;
            distance=abs(mapped-complex(state.z(1,:),state.z(2,:)));
            possible=nu>=state.latentSpeed(1) && nu<=state.latentSpeed(2) ...
                && ~(nu<=0 && A>0) && all(distance<=state.radius+defect);
        end

        function m=kernel(nu,A,k,poles)
            % Complex coefficient multiplying the course unit vector.
            % For a stopped braking member the backward moving history
            % starts after a delay. Split at that time before quadrature.
            if nu<=0
                if A>=0
                    m=zeros(size(poles));return
                end
                m=exp(-poles*(nu/A)).*kklTargetObserver.movingKernel(0,A,k,poles);
            else
                m=kklTargetObserver.movingKernel(nu,A,k,poles);
            end
        end

        function m=movingKernel(v,A,k,poles,age)
            if nargin<5,age=Inf;end
            if A==0
                rate=poles+1i*k*v;
                m=-v./rate;
                if isfinite(age),m=m.*(-expm1(-age*rate));end
                return
            end
            % Integrate h_minus directly after u=lambda*t. At a backward
            % stop the remaining constant tail is integrated analytically.
            persistent nodes weights
            if isempty(nodes)
                i=(1:31)';off=i./sqrt(4*i.^2-1);
                [basis,values]=eig(diag(off,1)+diag(off,-1),'vector');
                nodes=(real(values)+1)/2;weights=real(basis(1,:)).^2;
            end
            upper=min(32,poles*age);
            if A>0,upper=min(upper,poles*v/A);end
            t=nodes*(upper./poles);
            s=t.*(v-A*t/2);
            displacement=kklTargetObserver.chord(s,k);
            m=-(weights*(exp(-nodes*upper).*displacement)).*upper;
            tail=age;
            if A>0,tail=min(tail,v/A);end
            if isfinite(tail)
                m=m-exp(-poles*tail).*kklTargetObserver.chord(tail*(v-A*tail/2),k);
            end
        end

        function c=chord(s,k)
            angle=k*s/2;
            factor=ones(size(s));moving=angle~=0;
            factor(moving)=sin(angle(moving))./angle(moving);
            c=s.*factor.*exp(-1i*angle);
        end

        function [point,parameters]=decode(state,prior,limits,design)
            % Variable projection eliminates translation and unit direction.
            % Bounded Gauss-Newton steps improve the nominal fit. Safety
            % bounds below are independent of quadrature and fit accuracy.
            omega=design.poles(1);
            Q=diag([1,omega,omega^2])*[3,-3,1;2.5,-4,1.5;.5,-1,.5];
            z=complex(state.z(1,:),state.z(2,:)).';
            y=Q*(z-z(1));y(1)=y(1)+z(1);
            lo=limits(1,:);hi=limits(2,:);
            x=kklTargetObserver.project(prior,lo,hi,design.domain);
            % Account for the known admission initialization in the inverse:
            % Z(a)=rho(a) gives a finite backward moment with a point mass at
            % the oldest position. It tends to T as the transient decays.
            age=state.age;
            [res,m,d]=kklTargetObserver.residual(x,y,Q,design.poles,age);
            w0=y(2);f0=y(3);
            if abs(w0)>0
                a0=conj(w0)*f0/abs(w0);
                seed=kklTargetObserver.project([abs(w0),real(a0),imag(a0)/abs(w0)^2],lo,hi,design.domain);
                [r,b,c]=kklTargetObserver.residual(seed,y,Q,design.poles,age);
                if norm(r)<norm(res),x=seed;res=r;m=b;d=c;end
            end
            for iter=1:5
                D=zeros(4,3);
                for j=1:3
                    trial=x;
                    step=1e-5*max(1,abs(x(j)));
                    trial(j)=min(hi(j),x(j)+step);
                    if trial(j)==x(j),trial(j)=max(lo(j),x(j)-step);end
                    if trial(j)~=x(j)
                        r=kklTargetObserver.residual(trial,y,Q,design.poles,age);
                        D(:,j)=(r-res)/(trial(j)-x(j));
                    end
                end
                step=(D.'*D+1e-7*eye(3))\(D.'*res);
                accepted=false;
                for scale=[1,.5,.125]
                    trial=kklTargetObserver.project(x-scale*step.',lo,hi,design.domain);
                    [r,b,c]=kklTargetObserver.residual(trial,y,Q,design.poles,age);
                    if norm(r)<norm(res)
                        x=trial;res=r;m=b;d=c;accepted=true;break
                    end
                end
                if ~accepted || norm(step)<1e-7,break;end
            end
            speed=max(0,x(1));
            physical=[y(1)-m(1)*d;speed*d;(speed>0)*(x(2)+1i*x(3)*speed^2)*d];
            point=reshape([real(physical).';imag(physical).'],6,1);
            parameters=x;
        end

        function x=project(x,lo,hi,d)
            x=min(hi,max(lo,x));
            if x(1)<=0
                x(2)=min(0,x(2));return
            end
            maxA=d.accelerationNormBound;
            x(2)=min(maxA,max(-maxA,x(2)));
            maxK=min(d.yawRateMaximum/x(1),sqrt(max(0,maxA^2-x(2)^2))/x(1)^2);
            x(3)=min(maxK,max(-maxK,x(3)));
        end

        function [r,m,d]=residual(x,y,Q,poles,age)
            delay=0;
            if x(1)<0 && x(2)<0,delay=x(1)/x(2);end
            kernel=kklTargetObserver.movingKernel(max(0,x(1)),x(2),x(3),poles,max(0,age-delay));
            m=Q*(exp(-poles*delay).*kernel).';
            c=m(2:3)'*y(2:3);
            d=exp(1i*angle(c));
            delta=m(2:3)*d-y(2:3);
            r=[real(delta);imag(delta)];
        end

        function radius=jetRadii(state,x,design)
            % On a provably moving backward segment the Taylor remainder
            % is bounded by jerk*t^3/6. Bound the remaining clipped history
            % by travel plus the two terms of the subtracted quadratic jet.
            d=design.domain;l=design.poles;omega=l(1);
            [~,center,spread]=kklTargetObserver.outer(state,state.fix,state.fixRadius,design);
            vmin=max(0,norm(center)-spread);
            A=d.scalarAccelerationMaximum;v=d.speedMaximum;
            T=vmin/max(A,realmin);T=min(1,T);
            V=v+A*T;k=sin(d.sideslipMaximum)/d.rearAxleDistance;
            jerk=k^2*V^3+3*A*k*V;
            t1=exp(-l*T).*(T+1./l);
            t2=exp(-l*T).*(T^2+2*T./l+2./l.^2);
            rem=jerk./l.^3+2*v*t1+(A+d.accelerationNormBound)*t2/2;
            Q=diag([1,omega,omega^2])*[3,-3,1;2.5,-4,1.5;.5,-1,.5];
            moment=state.z*Q.';
            radius=abs(Q)*(state.radius+rem).'+vecnorm(moment-reshape(x,2,3)).';
        end

        function [posRadius,velocityCenter,velocityRadius]=outer(state,position,radius,design)
            % Outer projections of the exact pullback. Integration by parts
            % gives rho-T_i = integral exp(-lambda*t) v_back(t) dt.
            l=design.poles;d=design.domain;
            A=d.scalarAccelerationMaximum;v=d.speedMaximum;
            k=sin(d.sideslipMaximum)/d.rearAxleDistance;
            posRadius=min(vecnorm(state.z-position)+state.radius+v./l+A./l.^2);
            % |dv_back/dt| <= A + k*(v+A*t)^2 almost everywhere.
            spread=l.*(state.radius+radius)+(A+k*v^2)./l+2*k*v*A./l.^2+2*k*A^2./l.^3;
            [velocityRadius,i]=min(spread);
            velocityCenter=l(i)*(position-state.z(:,i));
        end
    end
end
