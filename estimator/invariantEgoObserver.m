classdef invariantEgoObserver
    % Displacement matching and body-frame velocity on extended planar pose.
    methods (Static)
        function s=initialize(p,yaw,v,pRadius,angleRadius,vRadius,cfg)
            gains=cfg.geometric;
            assert(all([gains.filterPole,gains.headingGain,gains.displacementScale,gains.velocityGain]>0));
            s=struct('p',p,'v',v,'w',invariantEgoObserver.rotate(yaw,v),'yaw',yaw, ...
                'pf',p,'pfRadius',pRadius,'mass',0,'b',zeros(2,1),'bRadius',0, ...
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

        function [proxy,radius]=velocityProxy(s,u,limits,cfg)
            % Magnitude of filtered inertial displacement is heading invariant.
            % Under forward motion the physical sideslip cone bounds v_x.
            V=cfg.ego.domain.speedMaximum;alpha=cfg.geometric.filterPole;
            epsP=cfg.measurement.gps.positionNoiseMaximum;model=cfg.ego.yaw;
            speed=norm(s.v);err=s.velocityRadius;
            if s.mass>0
                speed=min(V,alpha*norm(u.gnssPosition-s.pf)/s.mass);
                err=min(V+speed,(alpha*(epsP+s.pfRadius)+limits.acceleration/alpha)/s.mass);
            end
            lo=max(0,speed-err);hi=min(V,speed+err);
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
                    yl=lateral.lower;yu=lateral.upper;vy=lateral.center;
                else
                    yl=-hi*sin(cone);yu=hi*sin(cone);
                end
            end
            if yl>yu,yl=-hi*sin(cone);yu=hi*sin(cone);end
            vy=max(yl,min(yu,vy));
            proxy=[sqrt(max(0,speed^2-vy^2));vy];
            box=[lo*cos(cone),hi;yl,yu];
            radius=norm(max(abs(box-proxy),[],2));
        end

        function y=rotate(theta,x)
            y=[cos(theta),-sin(theta);sin(theta),cos(theta)]*x;
        end
    end
end
