classdef kklTargetObserver
    % Covariant Jordan chain. The sampled state uses a common planar gauge.
    % The controller transports it through the measured rigid ego increment,
    % then integrates the current target-position interpolant in frozen axes.
    % With F=exp(A*h), the radar Gramian is the integral of E*b*b'*E'/mu
    % for E=exp((A+mu*I/2)*t), 0<=t<=h. A true target under bounded
    % acceleration differs from its endpoint chord by at most aMax*h^2/8.
    % The translation and yaw impulse shapes enter before this radar step.
    % These are deterministic outer sums. Statistical independence is unused.
    methods (Static)
        function state=initialize(position,radius,d)
            j=(1:d.order).';l=d.bandwidth;
            travel=d.domain.speedMaximum*j/l+d.domain.scalarAccelerationMaximum*j.*(j+1)/(2*l^2);
            % One common admission error and an outer product of travel disks.
            P=2*(radius^2*ones(d.order)+d.order*diag(travel.^2));
            state=struct('z',repmat(position,1,d.order),'P',P, ...
                'fix',position,'fixRadius',radius,'latentSpeed',[-Inf;d.domain.speedMaximum], ...
                'signedSpeed',0,'fresh',true, ...
                'transportTravel',0,'transportYaw',zeros(d.order));
        end

        function s=transport(s,R,shift,origin,travel,chord)
            % All moments have unit translation mass. The yaw error multiplies
            % a known stack; its isotropic block shape uses the rank-two Gram.
            lever=s.z-origin;
            s.transportTravel=travel;
            s.transportYaw=2*chord^2*(lever.'*lever);
            s.fixRadius=s.fixRadius+travel+chord*norm(s.fix-origin);
            s.z=R*s.z+shift;s.fix=R*s.fix+shift;
        end

        function [F,right,W]=stepMatrices(l,m,h)
            % Exact Jordan flow, affine-input weight and the finite integral
            % of the radar shape. exp(mu*h/2) is included in the Gramian.
            j=(0:m-1).';u=l*h;
            g=real(exp(-u)*u.^j./factorial(j));
            F=zeros(m);
            for column=1:m,F(column:end,column)=g(1:m-column+1);end
            mass=gammainc(u,j+1,'lower');
            right=real(mass-(j+1).*gammainc(u,j+2,'lower')/u);
            % Split a total Young rate lambda equally over radar and transport.
            % Radar substep rate is lambda/2; transport uses the other half.
            rate=1.5*l;n=j+j.';
            W=2*l*(l./rate).^n.*factorial(n)./(factorial(j)*factorial(j).') ...
                .*real(gammainc(rate*h,n+1,'lower'))/rate;
        end

        function s=advance(s,position,radius,h,d)
            if isempty(position)
                position=s.fix;radius=s.fixRadius+h*d.domain.speedMaximum;
            end
            if h>0
                if h==d.samplePeriod
                    F=d.F;right=d.right;W=d.W;
                else
                    [F,right,W]=kklTargetObserver.stepMatrices(d.bandwidth,d.order,h);
                end
                mu=d.bandwidth/2;
                factor=exp(mu*h);
                loss=-expm1(-mu*h);
                % Minkowski outer sum for the common translation disk and
                % common rotation error impulse on this measured increment.
                P=s.P;
                if s.transportTravel>0 || any(s.transportYaw(:))
                    P=factor*P+2*(s.transportTravel^2*ones(d.order)+s.transportYaw)/loss;
                end
                mass=1-F*ones(d.order,1);left=mass-right;
                s.z=s.z*F.'+s.fix*left.'+position*right.';
                er=max(radius,s.fixRadius)+d.domain.accelerationNormBound*h^2/8;
                s.P=factor*(F*P*F.')+er^2*W;
                s.P=(s.P+s.P.')/2;
                s.latentSpeed=s.latentSpeed+h*d.domain.scalarAccelerationMaximum*[-1;1];
                s.latentSpeed(2)=min(s.latentSpeed(2),d.domain.speedMaximum);
                s.fresh=false;
            end
            s.fix=position;s.fixRadius=radius;s.transportTravel=0;s.transportYaw(:)=0;
        end

        function [point,fit,certificate]=decode(s,d,limits,restPossible)
            % T0 is the current radar fix. Apply the exact chirp recurrence
            % on moving signed-speed extensions, in unit SI parameter scales.
            l=d.bandwidth;m=d.order;n=m-1;j=(1:n).';t=j/l;
            D=complex(s.z(1,:)-s.fix(1),s.z(2,:)-s.fix(2)).';
            differences=l*([D(1);diff(D(1:n))]);
            B=[-ones(n,1),-1i*ones(n,1),t,1i*t,-1i*D(1:n),1i*t.*D(2:m)];
            M=[real(B);imag(B)];rhs=[real(differences);imag(differences)];
            [U,S,W]=svd(M,'econ');sv=diag(S);
            tol=eps*max(size(M))*sv(1);
            sigma=0;
            if numel(sv)==6,sigma=sv(6);end
            omegaMax=d.domain.yawRateMaximum;
            chiMax=d.domain.scalarAccelerationMaximum*sin(d.domain.sideslipMaximum)/d.domain.rearAxleDistance;
            I=eye(m);L=I(1:n,:)-[zeros(1,m);I(1:n-1,:)];
            rad=s.fixRadius;
            support=@(Q) sqrt(max(0,sum((Q*s.P).*Q,2)));
            % Supremum of the stacked row disturbances, with each signed
            % moment combination evaluated against the joint ellipsoid.
            dr=l*(support(L)+[rad;zeros(n-1,1)]);
            dO=support(I(1:n,:))+rad;dC=t.*(support(I(2:m,:))+rad);
            forcing=norm(dr+omegaMax*dO+chiMax*dC);
            jet=d.jet*D;
            w=jet(1);a=jet(2);omega=0;
            if abs(w)>0
                bodyAcceleration=a*conj(w/abs(w));
                omega=min(omegaMax,max(-omegaMax,imag(bodyAcceleration)/abs(w)));
            end
            % Use the two affine rows for a chirp-consistent nominal estimate
            % when the angular columns cannot be separated at sensor precision.
            if abs(w)>0 && m>=3
                chi=omega*real(a*conj(w/abs(w)))/abs(w);
                chi=min(chiMax,max(-chiMax,chi));
                adjusted=differences+1i*omega*D(1:n)-1i*chi*t.*D(2:m);
                w=adjusted(2)-2*adjusted(1);a=l*(adjusted(2)-adjusted(1));
            end
            % Prefer the declared constant-speed chart when its denominator
            % is resolved. Its use as a certificate requires A=0 in the prior.
            gap=D(2)-D(1);gapError=support(I(2,:)-I(1,:));
            constant=all(limits(:,2)==0);
            fullRegression=false;
            if constant && abs(gap)>max(tol,gapError)
                omega=l*imag(D(1)/gap);w=-(l+1i*omega)*D(1);a=complex(0);
            elseif sigma>tol && forcing/sigma<max(1,d.domain.speedMaximum)
                fullRegression=true;
                theta=W*((U.'*rhs)./sv);
                w=complex(theta(1),theta(2));a=complex(theta(3),theta(4));omega=theta(5);
            end
            % A parked target has coincident moments. The common gauge can
            % still have considerable translation uncertainty at admission.
            % The moving-state certificate below still covers slow motion.
            if restPossible && limits(1,1)<=0 && max(abs(D-D(1)))<=2*rad && abs(D(1))<=dO(1)
                w=complex(0);a=complex(0);omega=0;fullRegression=false;
            end
            direction=exp(1i*angle(w));speed=min(limits(2,1),max(max(0,limits(1,1)),abs(w)));
            along=max(limits(1,2),min(limits(2,2),real(conj(direction)*a)));
            curvature=0;
            if speed>0
                turnLimit=min(omegaMax,sqrt(max(0,d.domain.accelerationNormBound^2-along^2))/speed);
                curvature=min(limits(2,3),max(limits(1,3),omega/speed));
                curvature=min(turnLimit/speed,max(-turnLimit/speed,curvature));
            end
            omega=curvature*speed;chi=curvature*along;w=speed*direction;a=along*direction;
            f=(a+1i*omega*w)*(speed>0);
            fit=[speed,along,curvature];point=[s.fix;real(w);imag(w);real(f);imag(f)];
            theta=[real(w);imag(w);real(a);imag(a);omega;chi];
            res=norm(M*theta-rhs);
            parameterError=Inf;
            if sigma>tol,parameterError=(res+forcing)/sigma;end
            dv=min(parameterError,d.domain.speedMaximum+speed);
            da=min(parameterError,d.domain.scalarAccelerationMaximum+abs(a));
            turnError=min(parameterError,omegaMax+abs(omega));
            % Eliminating the two affine terms also gives an enclosure when
            % the full regression loses rank. Combine rows BEFORE bounding.
            if m>=3
                weights=[-2,1;-l,l];
                rows=weights*L(1:2,:);qO=weights*I(1:2,:);qC=(weights.*t(1:2).')*I(2:3,:);
                base=weights*differences(1:2);
                disk=l*(support(rows)+abs(weights(:,1))*rad) ...
                    +omegaMax*(abs(qO*D)+support(qO)+abs(sum(qO,2))*rad) ...
                    +chiMax*(abs(qC*D)+support(qC)+abs(sum(qC,2))*rad);
                dv=min(dv,abs(w-base(1))+disk(1));da=min(da,abs(a-base(2))+disk(2));
            end
            if constant && abs(gap)>gapError
                ratio=D(1)/gap;
                domega=l*(dO(1)+abs(ratio)*gapError)/(abs(gap)-gapError);
                turn=l*imag(ratio);
                turnError=min(turnError,abs(omega-turn)+domega);
                dv=min(dv,abs(w+(l+1i*turn)*D(1))+hypot(l,omegaMax)*dO(1)+abs(D(1))*domega);
            end
            % At an absorbing stop the retained parameter A can be nonzero
            % although the physical acceleration of the representative is zero.
            chartShift=abs((a+1i*omega*w)-f);
            df=min(abs(f)+d.domain.accelerationNormBound,chartShift+da+omegaMax*dv+abs(w)*turnError);
            if restPossible,dv=max(dv,abs(w));df=max(df,abs(f));end
            certificate=struct('radii',[rad;dv;df],'sigmaMinimum',sigma, ...
                'residual',res,'parameterErrorMoving',parameterError,'fullRank',sigma>tol, ...
                'usedFullRegression',fullRegression);
        end
    end
end
