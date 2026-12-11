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
            state=struct('z',repmat(position,1,d.order),'P',complex(P), ...
                'fix',position,'fixRadius',radius,'latentSpeed',[-Inf;d.domain.speedMaximum], ...
                'signedSpeed',0,'fresh',true,'channelRadius',radius+travel, ...
                'transportTravel',0,'transportYaw',complex(zeros(d.order)));
        end

        function s=transport(s,R,shift,origin,travel,chord)
            % All moments have unit translation mass. The yaw error multiplies
            % a known complex stack by one common scalar of bounded modulus.
            lever=s.z-origin;
            s.transportTravel=travel;
            lever=complex(lever(1,:),lever(2,:)).';
            s.transportYaw=chord^2*(lever*lever');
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
                % The positive Jordan weights split unit mass between
                % transported history and the entire noisy radar chord.
                impulse=s.transportTravel+sqrt(max(0,real(diag(s.transportYaw))));
                s.channelRadius=F*(s.channelRadius+impulse)+max(0,mass)*er;
                s.P=factor*(F*P*F.')+er^2*W;
                s.P=(s.P+s.P')/2;
                s.latentSpeed=s.latentSpeed+h*d.domain.scalarAccelerationMaximum*[-1;1];
                s.latentSpeed(2)=min(s.latentSpeed(2),d.domain.speedMaximum);
                s.fresh=false;
            end
            s.fix=position;s.fixRadius=radius;s.transportTravel=0;s.transportYaw(:)=0;
        end

        function [point,fit,certificate]=decode(s,d,limits,restPossible)
            if coder.target('MATLAB') && d.order==4 && exist('nrmmFourMomentDecodeV2Mex','file')==3
                domain=d.domain;
                parameters=[domain.speedMaximum;domain.scalarAccelerationMaximum;domain.sideslipMaximum; ...
                    domain.rearAxleDistance;domain.yawRateMaximum;domain.accelerationNormBound];
                [point,fit,certificate]=nrmmFourMomentDecodeV2Mex(s.z,complex(s.P),s.fix,s.fixRadius, ...
                    d.jet,d.bandwidth,limits,logical(restPossible),parameters,s.channelRadius);
            else
                [point,fit,certificate]=kklTargetObserver.decodeMoments(s,d,limits,restPossible);
            end
        end

        function [point,fit,certificate]=decodeMoments(s,d,limits,restPossible)
            % T0 is the current radar fix. Apply the exact chirp recurrence
            % on moving signed-speed extensions, in unit SI parameter scales.
            l=d.bandwidth;m=d.order;n=m-1;j=(1:n).';t=j/l;
            D=complex(s.z(1,:)-s.fix(1),s.z(2,:)-s.fix(2)).';
            differences=l*([D(1);diff(D(1:n))]);
            omegaMax=d.domain.yawRateMaximum;
            chiMax=d.domain.scalarAccelerationMaximum*sin(d.domain.sideslipMaximum)/d.domain.rearAxleDistance;
            I=eye(m);L=I(1:n,:)-[zeros(1,m);I(1:n-1,:)];
            rad=s.fixRadius;
            support=@(Q) min(sqrt(max(0,real(sum((Q*s.P).*conj(Q),2)))),abs(Q)*s.channelRadius);
            % Support of a signed row in the joint moment ellipsoid.
            dO=support(I(1:n,:))+rad;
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
            intrinsic=limits;
            fix=complex(s.fix(1),s.fix(2));position=fix;
            cells=zeros(4,48);cellCount=0;
            diskCenter=complex(0);diskRadius=Inf;
            turnRange=[-omegaMax;omegaMax];
            if m>=4
                moments=complex(s.z(1,1:4),s.z(2,1:4)).';
                data=jordanMomentConsistency.coefficients(s.z,s.P);
                [bPrior,oPrior]=jordanMomentConsistency.prior(l,limits,omegaMax);
                [br,orr,cells,cellCount]=jordanMomentConsistency.project(data,bPrior,oPrior);
                if br(1)<=br(2) && orr(1)<=orr(2)
                    turnRange=l*orr;
                    zr=jordanMomentConsistency.product(br,orr);
                    zr=[max(-chiMax/l^2,zr(1));min(chiMax/l^2,zr(2))];
                    if zr(1)<=zr(2)
                        % First two moving rows give W=w/lambda at fixed o,z=b*o.
                        q0=I(2,:)-3*I(1,:);qo=I(2,:)-2*I(1,:);qz=2*(I(3,:)-I(2,:));
                        oc=mean(orr);zc=mean(zr);
                        diskCenter=l*((q0+1i*(oc*qo-zc*qz))*D);
                        diskRadius=l*(support(q0+1i*(oc*qo-zc*qz))+hypot(2,oc)*rad ...
                            +diff(orr)/2*(abs(qo*D)+support(qo)+rad) ...
                            +diff(zr)/2*(abs(qz*D)+support(qz)));
                        speeds=[abs(diskCenter)-diskRadius;abs(diskCenter)+diskRadius];
                        intrinsic(:,1)=jordanMomentConsistency.intersect(limits(:,1),speeds);
                        acc=l*jordanMomentConsistency.product(br,intrinsic(:,1));
                        intrinsic(:,2)=jordanMomentConsistency.intersect(limits(:,2),acc);
                        if intrinsic(1,1)>0
                            k=jordanMomentConsistency.product(turnRange,1./flipud(intrinsic(:,1)));
                            intrinsic(:,3)=jordanMomentConsistency.intersect(limits(:,3),k);
                        end
                    end
                end
                [w,a,omega,position]=jordanMomentConsistency.representative(data,D,l,limits,w,a,omega,fix,rad,s.P(1:4,1:4),moments);
            end
            if m<4 && constant && abs(gap)>gapError
                omega=l*imag(D(1)/gap);w=-(l+1i*omega)*D(1);a=complex(0);
            end
            % A parked target has coincident moments. The common gauge can
            % still have considerable translation uncertainty at admission.
            % The moving-state certificate below still covers slow motion.
            if restPossible && limits(1,1)<=0 && max(abs(D-D(1)))<=2*rad && abs(D(1))<=dO(1)
                w=complex(0);a=complex(0);omega=0;position=fix;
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
            fit=[speed,along,curvature];
            point=[real(position);imag(position);real(w);imag(w);real(f);imag(f)];
            positionRadius=rad+abs(position-fix);
            res=norm(differences+w-t*a+1i*omega*D(1:n)-1i*chi*t.*D(2:m));
            dv=min(d.domain.speedMaximum+speed,abs(w-diskCenter)+diskRadius);
            da=d.domain.scalarAccelerationMaximum+abs(a);
            turnError=max(abs(turnRange-omega));
            % The two signed affine rows also bound the Cartesian outputs.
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
            if cellCount>0
                % Union across retained parameter cells, keeping each speed
                % interval paired with its acceleration and turn rate.
                velocityUnion=0;positionUnion=0;
                lower=Inf(1,3);upper=-Inf(1,3);
                moments=complex(s.z(1,1:4),s.z(2,1:4)).';
                for index=1:cellCount
                    box=cells(:,index);b=box(1:2);o=box(3:4);
                    speedBox=intrinsic(:,1);
                    minB=max([0,b(1),-b(2)]);
                    if minB>0
                        speedBox=jordanMomentConsistency.intersect(speedBox, ...
                            [0;max(abs(limits(:,2)))/(l*minB)]);
                    end
                    wRadius=speed+speedBox(2);pRadius=positionRadius;
                    if all(isfinite(b))
                        midpoint=[mean(b);mean(o)];halfWidth=[diff(b);diff(o)]/2;
                        [centers,radii]=jordanMomentConsistency.cellDisks( ...
                            moments,s.P(1:4,1:4),midpoint,halfWidth);
                        if all(isfinite(centers)) && all(isfinite(radii))
                            cellW=l*centers(2);cellRadius=l*radii(2);
                            wRadius=min(wRadius,abs(w-cellW)+cellRadius);
                            pRadius=min(pRadius,abs(position-centers(1))+radii(1));
                            speedBox=jordanMomentConsistency.intersect(speedBox, ...
                                [abs(cellW)-cellRadius;abs(cellW)+cellRadius]);
                        end
                    end
                    velocityUnion=max(velocityUnion,wRadius);
                    positionUnion=max(positionUnion,pRadius);
                    acc=jordanMomentConsistency.intersect(intrinsic(:,2), ...
                        l*jordanMomentConsistency.product(b,speedBox));
                    curvatureBox=intrinsic(:,3);
                    if speedBox(1)>0
                        curvatureBox=jordanMomentConsistency.intersect(curvatureBox, ...
                            l*jordanMomentConsistency.product(o,1./flipud(speedBox)));
                    end
                    local=[speedBox,acc,curvatureBox];
                    lower=min(lower,local(1,:));upper=max(upper,local(2,:));
                end
                dv=min(dv,velocityUnion);positionRadius=min(positionRadius,positionUnion);
                intrinsic=[lower;upper];
            end
            % At an absorbing stop the retained parameter A can be nonzero
            % although the physical acceleration of the representative is zero.
            chartShift=abs((a+1i*omega*w)-f);
            df=min(abs(f)+d.domain.accelerationNormBound,chartShift+da+omegaMax*dv+abs(w)*turnError);
            intrinsic(:,1)=jordanMomentConsistency.intersect(intrinsic(:,1),[speed-dv;speed+dv]);
            movingBounds=intrinsic;
            courseRadius=pi;
            if diskRadius<abs(diskCenter) && speed>0
                offset=abs(angle(diskCenter*conj(direction)));
                courseRadius=min(pi,offset+asin(diskRadius/abs(diskCenter)));
            end
            if dv<speed,courseRadius=min(courseRadius,asin(dv/speed));end
            if restPossible
                positionRadius=rad+abs(position-fix);
                dv=max(dv,abs(w));df=max(df,abs(f));
                intrinsic(1,1)=0;courseRadius=pi;
                intrinsic(:,2:3)=limits(:,2:3); % Include latent stopped parameters.
            end
            certificate=struct('radii',[positionRadius;dv;df],'residual',res, ...
                'intrinsicBounds',intrinsic,'movingBounds',movingBounds,'courseRadius',courseRadius, ...
                'usedMomentIdentity',m>=4,'usedFullRegression',false);
        end
    end
end
