classdef invariantEgoObserver
    % Sampled extended pose. Scalar angles parameterize SO(2) exactly.
    methods (Static)
        function s=initialize(p,yaw,v,pRadius,angleRadius,wRadius,cfg)
            g=cfg.geometric;alpha=g.filterPole;
            omega=cfg.ego.positionVelocity.bandwidth;
            assert(all(isfinite([alpha,omega,g.headingGain,g.accelerationScale])) && ...
                min([alpha,omega,g.headingGain,g.accelerationScale])>0);
            w=invariantEgoObserver.rotate(yaw,v);
            s=struct('p',p,'yaw',yaw,'w',w,'p1',p-w/alpha,'p2',p-2*w/alpha, ...
                'b1',zeros(2,1),'b2',zeros(2,1),'bError',[0;0], ...
                'previousFix',p,'angleRadius',angleRadius,'positionRadius',pRadius, ...
                'velocityRadius',wRadius,'mixedRadius',wRadius+omega*pRadius, ...
                'filterInitialError',[pRadius+wRadius/alpha;pRadius+2*wRadius/alpha], ...
                'inputPositionError',0,'gyroYaw',yaw,'gyroRadius',angleRadius,'age',0);
        end

        function s=advance(s,p,a,h,turn,turnRadius,limits,cfg)
            % The endpoint fix is available on this completed hold. Both GNSS
            % filters integrate its affine interpolant exactly. IMU forcing
            % uses the end reading, expressed in the ending gyro frame.
            g=cfg.geometric;alpha=g.filterPole;omega=cfg.ego.positionVelocity.bandwidth;
            slope=(p-s.previousFix)/h;
            u=alpha*h;decay=exp(-u);mass=-expm1(-u);
            e1=s.p1-s.previousFix+slope/alpha;
            e2=s.p2-s.previousFix+2*slope/alpha;
            s.p1=p-slope/alpha+decay*e1;
            s.p2=p-2*slope/alpha+decay*(e2+u*e1);
            b1=invariantEgoObserver.rotate(-turn,s.b1);
            b2=invariantEgoObserver.rotate(-turn,s.b2);
            s.b1=decay*b1+mass*a;
            s.b2=decay*(b2+u*b1)+(mass-u*decay)*a;
            inertialVector=alpha^2*(p-2*s.p1+s.p2);
            predictedYaw=s.yaw+turn;
            bodyVector=invariantEgoObserver.rotate(-predictedYaw,inertialVector);
            denominator=sum(s.b2.^2)+g.accelerationScale^2;
            innovation=(s.b2(1)*bodyVector(2)-s.b2(2)*bodyVector(1))/denominator;
            gain=-expm1(-h*g.headingGain);
            s.yaw=predictedYaw+gain*innovation;
            % Sampled comparison uses held-input and rotation defects. A
            % bound on the true acceleration suffices if jerk is unspecified.
            rate=cfg.ego.domain.yawRateMaximum;
            vmax=cfg.ego.domain.speedMaximum;
            accError=min(limits.acceleration+norm(a),cfg.measurement.imu.noiseMaximum ...
                +h*limits.bodyAccelerationRate+2*norm(a)*sin(min(pi,rate*h)/2));
            bErr=s.bError+2*sin(min(pi,turnRadius)/2)*[norm(b1);norm(b2)];
            s.bError=[decay*bErr(1)+mass*accError; ...
                decay*(bErr(2)+u*bErr(1))+(mass-u*decay)*accError];
            posNoise=cfg.measurement.gps.positionNoiseMaximum ...
                +min(limits.acceleration*h^2/8,vmax*h/2);
            s.age=s.age+h;
            s.inputPositionError=max(s.inputPositionError,posNoise);
            init=s.filterInitialError;t=alpha*s.age;
            mismatch=alpha^2*(4*s.inputPositionError+exp(-t)*((2+t)*init(1)+init(2)))+s.bError(2);
            q=sum(s.b2.^2)/denominator;
            predictedRadius=min(pi,s.angleRadius+turnRadius);
            % x -> x-gain*q*sin(x) is increasing on [0,pi].
            s.gyroYaw=s.gyroYaw+turn;s.gyroRadius=min(pi,s.gyroRadius+turnRadius);
            aboutGyro=abs(angle(exp(1i*(s.yaw-s.gyroYaw))))+s.gyroRadius;
            innovationError=norm(s.b2)*(norm(inertialVector)+norm(s.b2))/denominator;
            if isfinite(mismatch),innovationError=min(innovationError,norm(s.b2)*mismatch/denominator);end
            s.angleRadius=min([pi,aboutGyro,predictedRadius+abs(gain*innovation), ...
                predictedRadius-gain*q*sin(predictedRadius)+gain*innovationError]);
            acceleration=invariantEgoObserver.rotate(predictedYaw,a);
            % Exact second-order response around the affine position input.
            e=s.p-s.previousFix-acceleration/omega^2;
            j=s.w-slope-2*acceleration/omega;
            u=omega*h;decay=exp(-u);mass=-expm1(-u);
            s.p=p+acceleration/omega^2+decay*((1-u)*e+h*j);
            s.w=slope+2*acceleration/omega+decay*(-omega*u*e+(1+u)*j);
            % In inertial axes the forced errors (p,w-omega*p) form a
            % triangular Hurwitz system with identical diagonal poles.
            drive=accError+2*norm(a)*sin(predictedRadius/2)+omega^2*posNoise;
            old=s.mixedRadius;
            s.positionRadius=min(norm(p-s.p)+cfg.measurement.gps.positionNoiseMaximum, ...
                decay*(s.positionRadius+h*old)+2*mass*posNoise+(mass-u*decay)*drive/omega^2);
            s.mixedRadius=decay*old+mass*drive/omega;
            s.velocityRadius=min(vmax+norm(s.w),s.mixedRadius+omega*s.positionRadius);
            s.previousFix=p;
        end

        function y=rotate(theta,x)
            y=[cos(theta),-sin(theta);sin(theta),cos(theta)]*x;
        end
    end
end
