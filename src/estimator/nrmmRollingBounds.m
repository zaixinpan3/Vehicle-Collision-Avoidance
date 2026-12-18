classdef nrmmRollingBounds
    % Fixed-size force and momentum enclosures at each measured ego state.
    methods (Static)
        function data=calibration(cfg)
            v=cfg.vehicle;
            model=cfg.model;
            data.vehicle=struct('m',v.m,'gravity',v.gravity,'lf',v.lf,'lr',v.lr,'Iz',v.Iz);
            data.model=struct('kinematicSpeedRange',model.kinematicSpeedRange, ...
                'brakeHoldSpeed',model.brakeHoldSpeed,'kinematicLagSeconds',model.kinematicLagSeconds, ...
                'scheduleSpeedFloor',model.scheduleSpeedFloor);
            data.roadLoad=cfg.roadLoad;
            data.tire=nonlinearBicycleModel.tireParameters(cfg);
            data.accelerationNoise=cfg.outputFeedback.noiseBounds(2);
        end

        function s=settings(cfg)
            s=struct('steeringMaximum',cfg.outputFeedback.steeringMaximum,'wheelbase',cfg.vehicle.wheelbase, ...
                'yawRateMaximum',cfg.model.yawRateMaximum,'sideslipMaximum',cfg.model.sideslipMaximum);
        end

        function [limits,cone,rolling]=hold(body,dt,limits,data,settings,vmax,previousCone)
            cone=previousCone;
            bounded=~isempty(body) && all(isfinite(body),'all');
            rolling=false;
            vxBlend=data.model.kinematicSpeedRange(2);
            kinRate=vxBlend*tan(settings.steeringMaximum)/settings.wheelbase;
            lateral=vmax;rate=settings.yawRateMaximum;
            if bounded
                initialRate=max(abs(body(3,:)));
                rate=min(rate,max(initialRate,kinRate)+dt*limits.yawAcceleration);
                % The low-speed law relaxes toward lr*r_kin. The rolling law
                % contributes at most the tire acceleration plus the rotating-frame term.
                lateral=min(vmax,max(max(abs(body(2,:))),data.vehicle.lr*kinRate) ...
                    +dt*(limits.acceleration+rate*vmax));
                forward=body(1,1)-dt*(limits.acceleration+rate*lateral);
                rolling=forward>vxBlend;
                if rolling
                    rate=initialRate+dt*limits.yawAcceleration;
                    speed=norm(max(abs(body(1:2,:)),[],2))+dt*limits.acceleration;
                    lateral=min(lateral,max(abs(body(2,:)))+dt*(limits.acceleration+rate*speed));
                end
                cone=max(settings.sideslipMaximum,atan2(lateral,max(0,forward)));
            end
            if ~rolling
                lag=data.model.kinematicLagSeconds;
                ay=(data.vehicle.lr*kinRate+lateral)/lag+vxBlend*rate;
                limits.acceleration=hypot(limits.acceleration,ay);
                limits.yawAcceleration=max(limits.yawAcceleration,(kinRate+rate)/lag);
            end
        end

        function [increment,measuredLimits]=increment(body,h,previousRate,rate,noise,input,limits,base,data,wheelbase,spread,vmax,rolling,intervalKernel)
            measuredLimits=limits;
            increment=[h*(previousRate+rate)/2;noise*h+limits.yawAcceleration*h^2/4];
            if rolling
                measuredLimits=intervalKernel(body,previousRate,rate, ...
                    noise,input,h,limits,data,spread);
                increment(2)=noise*h+measuredLimits.yawAcceleration*h^2/4;
            end
            % If the whole hold is kinematic the yaw ODE has an exponential
            % kernel. The unknown forward speed enters only through the steering.
            rateMax=max(abs(body(3,:)))+h*limits.yawAcceleration;
            change=h*(base.acceleration+vmax*rateMax);
            slab=body(1,:)+[-change,change];
            if slab(2)<=data.model.kinematicSpeedRange(1)
                mass=-data.model.kinematicLagSeconds*expm1(-h/data.model.kinematicLagSeconds);
                drive=sort(slab*tan(input(1))/wheelbase);
                exact=[mass*previousRate+(h-mass)*mean(drive);mass*noise+(h-mass)*diff(drive)/2];
                if exact(2)<increment(2),increment=exact;end
            end
        end

        function limits=interval(body,r0,r1,noise,u,h,limits,cfg,spread)
        % Bound forces over the preceding measured hold, including the opposing
        % front and rear moments. Each sweep intersects a known reachable slab.
            v=cfg.vehicle;tire=cfg.tire;
            c=cos(u(1));s=sin(u(1));variation=[1-spread,1+spread];
            fx=sort(u(2)*tire.longitudinalForceScale.*variation,2);
            capacity=tire.longitudinalForceScale*sqrt(max(0,1-u(2)^2));
            speed=norm(max(abs(body(1:2,:)),[],2))+h*limits.acceleration;
            for pass=1:4
                r=[min(r0,r1)-noise,max(r0,r1)+noise]+[-1,1]*h*limits.yawAcceleration/2;
                rate=max(abs(r));dv=h*(limits.acceleration+rate*speed);
                slab=body(1:2,:)+[-dv,dv];
                if slab(1,1)<=cfg.model.kinematicSpeedRange(2),return;end
                num=slab(2,:)+[v.lf*r;-v.lr*fliplr(r)];
                quotient=[num./slab(1,1),num./slab(1,2)];
                angle=atan([min(quotient,[],2),max(quotient,[],2)])-[u(1);0];
                if any(abs(angle)>=pi/2,'all'),return;end
                slip=tan(angle);magnitude=abs(slip);
                % Fiala force magnitude increases with stiffness, slip and capacity.
                % Scaling both tire parameters by one factor scales the force by it.
                load=capacity.*(1-(1-min(1,tire.corneringStiffness.*magnitude./max(3*capacity,realmin))).^3);
                force=-sign(slip).*load;
                fy=[min(force.*(1-spread*sign(force)),[],2),max(force.*(1+spread*sign(force)),[],2)];
                front=sort(s*fx(1,:))+c*fy(1,:);
                yaw=(v.lf*front-v.lr*fliplr(fy(2,:)))/v.Iz;
                ax=(c*fx(1,:)+fx(2,:)+sort(-s*fy(1,:))-fliplr(nonlinearBicycleModel.roadLoad(slab(1,:),cfg)))/v.m;
                ay=(front+fy(2,:))/v.m;
                limits.acceleration=min(limits.acceleration,hypot(max(abs(ax)),max(abs(ay)))+1e-9);
                limits.yawAcceleration=min(limits.yawAcceleration,max(abs(yaw))+1e-9);
            end
        end

        function next=momentum(prior,hasPrior,time,box,available,input,acceleration,cfg,holdBounds,spread)
            % S = vx + tan(delta)*Z, Z = (lr*vy + Iz*r/m)/L. Eliminating the two
            % lateral axle forces leaves drive, road load and a rotating-frame term.
            vehicle=cfg.vehicle;
            weights=[vehicle.lr,vehicle.Iz/vehicle.m]/(vehicle.lf+vehicle.lr);
            tire=cfg.tire;
            if available && all(isfinite(box),'all')
                % Longitudinal IMU force is monotone in speed, up to the bounded
                % front lateral tire projection, friction variation and sensor error.
                capacity=tire.longitudinalForceScale(:)/vehicle.m;
                drive=input(2)*([cos(input(1)),1]*capacity);
                noise=cfg.accelerationNoise;
                variation=noise+abs(drive)*spread;
                if box(1,2)>cfg.model.kinematicSpeedRange(1)
                    fade=1-tanh(cfg.model.kinematicSpeedRange(1)/cfg.model.brakeHoldSpeed);
                    lateral=abs(sin(input(1)))*capacity(1)*sqrt(max(0,1-input(2)^2));
                    variation=variation+(1+spread)*(lateral+abs(min(0,drive))*fade);
                end
                speed=box(1,:);
                measured=acceleration(1)+variation*[1,-1];
                force=@(v) max(0,drive)+min(0,drive)*tanh(v/cfg.model.brakeHoldSpeed) ...
                    -nonlinearBicycleModel.roadLoad(v,cfg)/vehicle.m;
                values=force(speed);
                roundoff=64*eps(max([1,abs(values),abs(measured)]));
                measured=measured+roundoff*[1,-1];
                assert(values(2)<=measured(1) && values(1)>=measured(2), ...
                    'onlineNrmmTrackingRuntime:inconsistentLongitudinalForce','The IMU and longitudinal force intervals are disjoint.');
                active=[values(1)>measured(1),values(2)<measured(2)];
                if any(active)
                    % Retain the outer brackets, including at a flat portion of the law.
                    lo=repmat(speed(1),1,2);hi=repmat(speed(2),1,2);
                    for k=1:16
                        mid=(lo+hi)/2;above=force(mid)>measured;
                        lo(above)=mid(above);hi(~above)=mid(~above);
                    end
                    if active(1),speed(1)=lo(1);end
                    if active(2),speed(2)=hi(2);end
                    box(1,:)=speed;
                end
                if box(1,2)<=cfg.model.kinematicSpeedRange(1)
                    lag=cfg.model.kinematicLagSeconds;
                    coefficient=vehicle.lr*tan(input(1))/(vehicle.lf+vehicle.lr)+lag*box(3,:);
                    product=box(1,:).'*coefficient;
                    lateralSpeed=[min(product(:)),max(product(:))]-lag*acceleration(2)+lag*noise*[-1,1];
                    box(2,:)=[max(box(2,1),lateralSpeed(1)-roundoff),min(box(2,2),lateralSpeed(2)+roundoff)];
                end
                assert(all(box(:,1)<=box(:,2)),'onlineNrmmTrackingRuntime:inconsistentBodyFlow', ...
                    'The measured braking force and predicted body velocity are disjoint.');
            end
            tangent=tan(input(1));
            next=struct('time',time,'body',box,'tangent',0,'momentum',box(1,:));
            if ~hasPrior || ~available || ...
                    any(~isfinite(prior.body),'all') || abs(input(1))>=pi/2
                return
            end
            dt=next.time-prior.time;
            yawSlab=prior.body(3,:)+dt*holdBounds.yawAcceleration*[-1,1];
            speedMax=norm(max(abs(prior.body(1:2,:)),[],2))+dt*holdBounds.acceleration;
            drift=dt*(holdBounds.acceleration+max(abs(yawSlab))*speedMax);
            slab=prior.body(1:2,:)+drift*[-1,1];
            if slab(1,1)<=max([cfg.model.kinematicSpeedRange(2),cfg.model.scheduleSpeedFloor,.2*cfg.model.brakeHoldSpeed])
                % In the transition, integrate the body velocity itself. The two
                % acceleration laws mix convexly, so their endpoint bounds suffice.
                capacity=tire.longitudinalForceScale(:)/vehicle.m;
                drive=input(2)*([cos(input(1)),1]*capacity);
                traction=drive+abs(drive)*spread*[-1,1];
                lateral=(1+spread)*sqrt(max(0,1-input(2)^2))*capacity;
                along=traction+abs(sin(input(1)))*lateral(1)*[-1,1];
                across=input(2)*capacity(1)*sin(input(1));
                across=across+(abs(across)*spread+[abs(cos(input(1))),1]*lateral)*[-1,1];
                lateralTurn=slab(2,:).'*yawSlab;forwardTurn=slab(1,:).'*yawSlab;
                axleRate=sort(slab(1,:)*tangent/(vehicle.lf+vehicle.lr));
                relaxed=(vehicle.lr*axleRate-fliplr(slab(2,:)))/cfg.model.kinematicLagSeconds;
                kinDrive=traction;
                if input(2)<0
                    fade=traction.'*tanh(slab(1,:)/cfg.model.brakeHoldSpeed);
                    kinDrive=[min(fade(:)),max(fade(:))];
                end
                roll=[along;across-[max(forwardTurn(:)),min(forwardTurn(:))]];
                kin=[kinDrive;relaxed];
                speedRange=cfg.model.kinematicSpeedRange;
                blend=min(1,max(0,(slab(1,:)-speedRange(1))/diff(speedRange)));
                blend=blend.^2.*(3-2*blend);
                first=blend(1)*roll+(1-blend(1))*kin;last=blend(2)*roll+(1-blend(2))*kin;
                rate=[min(first(:,1),last(:,1)),max(first(:,2),last(:,2))];
                rate(1,:)=rate(1,:)+[min(lateralTurn(:)),max(lateralTurn(:))] ...
                    -fliplr(nonlinearBicycleModel.roadLoad(slab(1,:),cfg))/vehicle.m;
                predicted=prior.body(1:2,:)+dt*rate;
                guard=64*eps(max(1,max(abs(predicted),[],2)));
                if input(2)<=0 && slab(1,1)<=.2*cfg.model.brakeHoldSpeed
                    predicted=[min(predicted(:,1),0),max(predicted(:,2),0)];
                end
                next.body(1:2,:)=[max(box(1:2,1),predicted(:,1)-guard),min(box(1:2,2),predicted(:,2)+guard)];
                assert(all(next.body(1:2,1)<=next.body(1:2,2)), ...
                    'onlineNrmmTrackingRuntime:inconsistentBodyFlow','The body flow and sensor enclosures are disjoint.');
                next.momentum=next.body(1,:);
                return
            end
            drive=input(2)*([1/cos(input(1)),1]*tire.longitudinalForceScale)/vehicle.m;
            load=nonlinearBicycleModel.roadLoad(slab(1,:),cfg)/vehicle.m;
            crossSpeed=slab(2,:)+sort(-weights(1)*tangent*slab(1,:));
            products=yawSlab.'*crossSpeed;
            rate=drive+abs(drive)*spread*[-1,1]-fliplr(load)+[min(products(:)),max(products(:))];
            % Re-express the previous interval in the newly applied steering angle
            % exactly once. At constant steering the coordinate shift is zero.
            start=prior.momentum+sort((tangent-prior.tangent)*(weights*prior.body(2:3,:)));
            predicted=start+dt*rate;
            offset=sort(tangent*(weights*box(2:3,:)));
            measured=box(1,:)+offset;
            guard=64*eps(max([1,abs(predicted),abs(measured)]));
            next.tangent=tangent;
            next.momentum=[max(predicted(1)-guard,measured(1)),min(predicted(2)+guard,measured(2))];
            assert(next.momentum(1)<=next.momentum(2),'onlineNrmmTrackingRuntime:inconsistentMomentum', ...
                'The applied-input momentum and sensor enclosures are disjoint.');
            next.body(1,:)=[max(box(1,1),next.momentum(1)-offset(2)-guard), ...
                            min(box(1,2),next.momentum(2)-offset(1)+guard)];
        end
    end
end
