classdef invariantEgoObserver
    % Displacement matching and body-frame velocity on extended planar pose.
    methods (Static)
        function s=initialize(p,yaw,v,pRadius,angleRadius,vRadius,cfg)
            gains=cfg.geometric;
            assert(all([gains.filterPole,gains.headingGain,gains.displacementScale,gains.velocityGain]>0));
            s=struct('p',p,'v',v,'w',invariantEgoObserver.rotate(yaw,v),'yaw',yaw, ...
                'pf',p,'pfRadius',pRadius,'mass',0,'speedDefect',0,'b',zeros(2,1),'bRadius',0, ...
                'previousFix',p,'previousFixRadius',pRadius,'positionRadius',pRadius, ...
                'angleRadius',angleRadius,'velocityRadius',vRadius,'gyroYaw',yaw,'gyroRadius',angleRadius);
        end

        function cfg=defaults(cfg)
            % Accept saved configurations from before displacement matching.
            if ~isfield(cfg,'geometric') || ~all(isfield(cfg.geometric, ...
                    {'velocityGain','displacementScale','targetOrder','filterPole','headingGain','targetBandwidth'}))
                defaults=nrmmTrackingConfig();g=defaults.geometric;
                if isfield(cfg,'geometric')
                    fields=fieldnames(g);
                    for j=1:numel(fields)
                        name=fields{j};
                        if isfield(cfg.geometric,name),g.(name)=cfg.geometric.(name);end
                    end
                end
                cfg.geometric=g;
            end
        end

        function [s,cfg]=upgrade(s,cfg)
            % Resume an extended-pose checkpoint using its certified prior.
            % A new displacement filter starts with the current pose as origin.
            cfg=invariantEgoObserver.defaults(cfg);
            v=invariantEgoObserver.rotate(-s.yaw,s.w);
            radius=s.velocityRadius+2*norm(v)*sin(s.angleRadius/2);
            previous=s.previousFix;
            s=invariantEgoObserver.initialize(s.p,s.yaw,v,s.positionRadius,s.angleRadius,radius,cfg);
            s.previousFix=previous;s.previousFixRadius=cfg.measurement.gps.positionNoiseMaximum;
        end

        function s=advance(s,p,a,h,turn,turnRadius,limits,cfg,proxy,proxyRadius)
            % Integrate in axes frozen at the end of the measured gyro increment.
            % An optional proxy disk encloses the END body velocity. Without
            % a proxy the body channel only integrates acceleration and gyro.
            g=cfg.geometric;alpha=g.filterPole;
            ep=cfg.measurement.gps.positionNoiseMaximum;vmax=cfg.ego.domain.speedMaximum;
            rot=@invariantEgoObserver.rotate;
            angularChord=2*sin(min(pi,turnRadius)/2);
            accelerationError=min(limits.acceleration+norm(a),cfg.measurement.imu.noiseMaximum ...
                +h*limits.bodyAccelerationRate+2*norm(a)*sin(min(pi,cfg.ego.domain.yawRateMaximum*h)/2));
            start=rot(-turn,s.v);
            oldRadius=s.velocityRadius+angularChord*norm(s.v);
            predicted=start+h*a;
            predictedRadius=min(vmax+norm(predicted),oldRadius+h*accelerationError);
            if nargin>=10
                blend=-expm1(-g.velocityGain*h);
                s.v=(1-blend)*predicted+blend*proxy;
                s.velocityRadius=min([vmax+norm(s.v), ...
                    (1-blend)*predictedRadius+blend*proxyRadius,proxyRadius+norm(proxy-s.v)]);
            else
                s.v=predicted;s.velocityRadius=predictedRadius;
            end
            mass=-expm1(-alpha*h);decay=exp(-alpha*h);
            % Exact integral of c(s) against exp(-alpha*(t-s)) on this hold.
            % An older checkpoint can always use the global speed disk.
            if ~isfield(s,'speedDefect'),s.speedDefect=2*vmax*s.mass/alpha;end
            aMax=min(limits.acceleration,norm(a)+cfg.measurement.imu.noiseMaximum+h*limits.bodyAccelerationRate);
            weight=(mass/alpha-(1-s.mass)*h*decay)/alpha;
            s.speedDefect=decay*s.speedDefect+max(0,weight)*aMax;
            s.mass=decay*s.mass+mass;
            right=1-mass/(alpha*h);left=mass-right;
            s.pf=decay*s.pf+left*s.previousFix+right*p;
            chordError=min(limits.acceleration*h^2/8,vmax*h/2);
            s.pfRadius=decay*s.pfRadius+left*s.previousFixRadius+right*ep+mass*chordError;
            previousLength=norm(s.b);
            s.b=decay*rot(-turn,s.b)+(left*start+right*s.v)/alpha;
            % Integrate the velocity interpolant. Compare to the ideal end
            % axes using endpoint disks and an intersample speed-change bound.
            velocityChord=min(2*vmax,limits.acceleration*h/2);
            s.bRadius=decay*(s.bRadius+angularChord*previousLength) ...
                +(left*oldRadius+right*s.velocityRadius+mass*velocityChord)/alpha;
            predictedYaw=s.yaw+turn;
            inertial=p-s.pf;body=rot(-predictedYaw,inertial);
            denom=sum(s.b.^2)+g.displacementScale^2;
            innovation=(s.b(1)*body(2)-s.b(2)*body(1))/denom;
            gain=-expm1(-h*g.headingGain);s.yaw=predictedYaw+gain*innovation;
            predictedAngle=min(pi,s.angleRadius+turnRadius);
            s.gyroYaw=s.gyroYaw+turn;s.gyroRadius=min(pi,s.gyroRadius+turnRadius);
            angleDistance=@(x) abs(atan2(sin(x),cos(x)));
            mismatch=ep+s.pfRadius+s.bRadius;
            s.angleRadius=min([pi,s.gyroRadius+angleDistance(s.yaw-s.gyroYaw), ...
                predictedAngle+abs(gain*innovation)]);
            if norm(s.b)>mismatch
                center=atan2(inertial(2),inertial(1))-atan2(s.b(2),s.b(1));
                s.angleRadius=min(s.angleRadius,angleDistance(center-s.yaw)+asin(mismatch/norm(s.b)));
            end
            % Exact held first-order position correction against an affine fix.
            kp=cfg.ego.positionVelocity.bandwidth;mass=-expm1(-kp*h);
            right=1-mass/(kp*h);left=mass-right;
            s.w=rot(s.yaw,s.v);
            s.p=exp(-kp*h)*s.p+left*s.previousFix+right*p+mass*s.w/kp;
            s.positionRadius=min(ep+norm(p-s.p),exp(-kp*h)*s.positionRadius+left*s.previousFixRadius ...
                +right*ep+mass*(chordError+(s.velocityRadius+2*norm(s.v)*sin(s.angleRadius/2) ...
                +min(2*vmax,limits.acceleration*h))/kp));
            s.previousFix=p;s.previousFixRadius=ep;
        end

        function [interval,nominal]=speedInterval(s,fix,fixRadius,cfg,acceleration)
            % The ideal displacement differs from c*w by at most speedDefect.
            vmax=cfg.ego.domain.speedMaximum;
            interval=[0;vmax];nominal=norm(s.v);c=s.mass/cfg.geometric.filterPole;
            if c>0 && isfield(s,'speedDefect')
                distance=norm(fix-s.pf);error=s.speedDefect+fixRadius+s.pfRadius;
                interval=[max(0,(distance-error)/c);min(vmax,(distance+error)/c)];
                nominal=distance/c;
                % On a straight arc with constant tangential acceleration,
                % the first moment gives the exact speed lag. Normal
                % acceleration makes no contribution to dot(norm(v)).
                if nargin>=5 && norm(s.v)>0
                    decay=max(0,1-s.mass);
                    moment=s.mass;
                    if decay>0,moment=moment+decay*log1p(-s.mass);end
                    lag=max(0,moment)/(s.mass*cfg.geometric.filterPole);
                    nominal=nominal+lag*dot(s.v/norm(s.v),acceleration);
                end
                if interval(1)>interval(2),interval=[0;vmax];end
                nominal=min(interval(2),max(interval(1),nominal));
            end
        end

        function [proxy,radius]=boxProxy(box,speed,nominal)
            % Enclose the intersection of the speed annulus and a body box.
            % Square-root bounds use the nearest/farthest lateral velocity.
            prior=box;vy=box(2,:);near=max([0,vy(1),-vy(2)]);
            xmax=sqrt(max(0,speed(2)^2-near^2));
            box(1,:)=[max(box(1,1),-xmax),min(box(1,2),xmax)];
            if box(1,1)>=0
                box(1,1)=max(box(1,1),sqrt(max(0,speed(1)^2-max(abs(vy))^2)));
            end
            box(2,:)=[max(vy(1),-speed(2)),min(vy(2),speed(2))];
            % An incompatible speed slab supplies no tightening. The joint
            % measurement checks still apply to the original body hypothesis.
            if any(box(:,1)>box(:,2)),box=prior;end
            proxy=mean(box,2);
            if isfinite(nominal)
                forward=sqrt(max(0,nominal^2-proxy(2)^2));
                proxy(1)=min(box(1,2),max(box(1,1),forward));
            end
            radius=norm(max(abs(box-proxy),[],2));
        end

        function [proxy,radius]=velocityProxy(s,u,~,cfg)
            % Magnitude of filtered inertial displacement is heading invariant.
            % Under forward motion the physical sideslip cone bounds v_x.
            epsP=cfg.measurement.gps.positionNoiseMaximum;model=cfg.ego.yaw;
            [interval,nominal]=invariantEgoObserver.speedInterval(s,u.gnssPosition,epsP,cfg,u.bodyAcceleration);
            lo=interval(1);hi=interval(2);speed=mean(interval);err=(hi-lo)/2;
            cone=model.sideslipDomainMaximum;
            vy=model.rearAxleDistance*u.yawRate;
            ey=model.rearAxleDistance*(cfg.measurement.gyroscope.noiseMaximum+model.singleTrackYawRateMismatchMaximum);
            yl=max(-hi*sin(cone),vy-ey);yu=min(hi*sin(cone),vy+ey);
            if isfield(cfg.ego,'model') && ~isempty(u.heldInput)
                sensors=struct('velocityNoiseMaximum',err,'gyroscopeNoiseMaximum',cfg.measurement.gyroscope.noiseMaximum, ...
                    'accelerometerNoiseMaximum',cfg.measurement.imu.noiseMaximum);
                lateral=nrmmEgoCourseGeometry("lateralVelocity",[speed;0],u.yawRate,u.bodyAcceleration, ...
                    u.heldInput,cfg.ego.model,sensors,cone);
                if lateral.consistent
                    yl=lateral.lower;yu=lateral.upper;
                else
                    yl=-hi*sin(cone);yu=hi*sin(cone);
                end
            end
            if yl>yu,yl=-hi*sin(cone);yu=hi*sin(cone);end
            [proxy,radius]=invariantEgoObserver.boxProxy([lo*cos(cone),hi;yl,yu],interval,nominal);
        end

        function y=rotate(theta,x)
            y=[cos(theta),-sin(theta);sin(theta),cos(theta)]*x;
        end
    end
end
