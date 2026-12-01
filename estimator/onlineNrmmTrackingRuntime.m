function varargout = onlineNrmmTrackingRuntime(action, varargin)
% onlineNrmmTrackingRuntime Run the cascaded measured-input NRMM observer.
%
% Every frame provides GNSS position, body acceleration, gyro yaw rate and
% optional radar relative position. Direct GNSS velocity fields are ignored.
% A four-state sampled position/IMU observer reconstructs inertial velocity;
% its evolving error ball is supplied to the body-velocity and NRMM cascade.
% Internal gnssVelocity fields retain the numeric kernel's historical name
% but always contain this reconstructed estimate, never a sensed velocity.
% The position/IMU observer couples yaw back into the ego cascade. Historical
% cascade ISS results apply conditionally to a bounded velocity-input error;
% they are not a stability proof of the enlarged interconnection.
% Yaw uses a continuous vector innovation and gyro propagation. Its correction
% does not branch on an informative-course flag. A separate circle-set audit
% may be uninformative without disabling the numerical observer.
% GNSS/radar predictors reset on sample arrivals. The remaining continuous
% states use held-input RK4. Numerical defects, sampling and model uncertainty
% enter separate conditional enclosures; no floating-point interval proof is
% claimed. See ALGORITHM.md for the position-only observation model.
% prepareTarget synthesizes and caches the target design from the operating bounds.
% targetPoint returns empty motion until the current velocity set or perceived heading resolves the
% state. An optional relative perception heading can initialize a target at rest.
% It advances the target point channel from timestamped radar
% positions transformed by a synchronized ego hypothesis. It returns the
% updated observer state, propagated error intervals in track.motionBounds,
% and [heading; speed; tangential acceleration; slip].

    action = lower(string(action));
    if ~isscalar(action)
        error("onlineNrmmTrackingRuntime:invalidAction", ...
            "action must be 'initialize', 'step', 'sample', 'output', 'measurement', 'resetTarget', 'prepareTarget', or 'targetPoint'.");
    end
    switch action
        case "egosample"
            [varargout{1},varargout{2}]=localEgoSample(varargin{:});
        case "preparetarget"
            varargout{1}=localPointDesign(varargin{:},true);
        case "targetdesign"
            [varargout{1},varargout{2},varargout{3},varargout{4}]=localPointDesign(varargin{1},true);
        case "targetsample"
            [varargout{1},varargout{2}]=localTargetSample(varargin{:},[]);
        case "targetpoint"
            [varargout{1},varargout{2}]=localTargetPoint(varargin{:});
        case "initialize"
            varargout{1} = localInitialize(varargin{:});
        case "step"
            if nargout>1
                [varargout{1}, varargout{2}] = localStep(varargin{:});
            else
                varargout{1} = localStep(varargin{:});
            end
        case "sample"
            [varargout{1},varargout{2}] = localStep(varargin{:},true);
        case "output"
            varargout{1} = localCurrentOutput(varargin{:});
        case "measurement"
            % Read the same bounded sensor geometry without advancing any
            % observer state. Track acquisition can retain this information
            % before the target-state observer has been initialized.
            varargout{1} = localSynchronizedInput(varargin{2},varargin{1});
        case "resettarget"
            varargout{1} = localResetTarget(varargin{:});
        otherwise
            error("onlineNrmmTrackingRuntime:invalidAction", ...
                "action must be 'initialize', 'step', 'sample', 'output', 'measurement', 'resetTarget', 'prepareTarget', or 'targetPoint'.");
    end
end

function [runtime,output]=localEgoSample(runtime,y,input,member,cfg,knownInitialEgo,egoOutputOnly)
% Update the same GNSS/IMU observer used by the standalone estimator.
    if nargin<6,knownInitialEgo=[];end
    if nargin<7,egoOutputOnly=false;end
    assert(isempty(knownInitialEgo) || isempty(runtime),'onlineNrmmTrackingRuntime:initialEgoReset', ...
        'An exact ego prior applies only at initialization.');
    bias=member.sensorBias;
    position=y.position-bias(1:2);
    if isempty(runtime)
        persistent calibrations designs observerSettings
        calibration={cfg.vehicle,cfg.tire,cfg.model,cfg.roadLoad,cfg.target,cfg.outputFeedback.noiseBounds, ...
            cfg.outputFeedback.sensorPeriod,cfg.collision.encounterRangeMeters};
        % Preparation can cover several vehicle calibrations in one campaign.
        % Cache only immutable designs. Every encounter initializes fresh state.
        index=[];
        for i=1:numel(calibrations)
            if isequaln(calibrations{i},calibration),index=i;break;end
        end
        if isempty(index)
            integration=estimatorConfigurationFromController(estimatorControllerIntegrationConfig(),cfg);
            settings=integration.observer;
            settings.runtime.samplePeriod=cfg.outputFeedback.sensorPeriod;
            bounds=cfg.outputFeedback.noiseBounds;
            settings.measurement.gps.positionNoiseMaximum=bounds(1);
            settings.measurement.imu.noiseMaximum=bounds(2);
            settings.measurement.gyroscope.noiseMaximum=bounds(3);
            settings.measurement.radar.noiseMaximum=bounds(4);
            design=synthesizeNrmmObserverGains(settings);
            calibrations{end+1}=calibration;
            designs{end+1}=design;
            observerSettings{end+1}=settings;
        else
            design=designs{index};
            settings=observerSettings{index};
        end
        options=struct('initialTime',y.time,'egoInitialPosition',position, ...
            'egoInitialYaw',member.ego(3),'egoInitialBodyVelocity',member.ego(4:5), ...
            'targetInitialState',zeros(6,1));
        if ~isempty(knownInitialEgo)
            options.egoInitialPosition=knownInitialEgo(1:2);
            options.egoInitialYaw=knownInitialEgo(3);
            options.egoInitialBodyVelocity=knownInitialEgo(4:5);
            options.initialErrorBounds=struct('yaw',0,'bodyVelocity',0);
        end
        runtime=localInitialize(settings,options,design);
    end
    frame=struct('time',y.time,'xGps',position(1),'yGps',position(2), ...
        'longitudinalAcceleration',y.acceleration(1)-bias(3), ...
        'lateralAcceleration',y.acceleration(2)-bias(4),'yawRateMeasured',y.yawRate-bias(5), ...
        'heldSteeringAngle',input(1),'heldBrakingRatio',input(2), ...
        'radarRelativePosition',[NaN;NaN],'radarDetectionAvailable',false);
    if ~isfield(runtime,'rollingLimits'),runtime.rollingLimits=runtime.positionErrorBound.holdBounds;end
    limits=runtime.rollingLimits;
    prior=[];
    if isfield(runtime,'rollingMomentum'),prior=runtime.rollingMomentum;end
    % The sampled observer also propagates to the next reading. Prove that
    % both intervals stay on the rolling branch before using its force cap.
    dt=2*runtime.samplePeriod;
    body=[];
    if ~isempty(prior),body=prior.body;
    elseif ~isempty(knownInitialEgo),body=repmat(knownInitialEgo(4:6),1,2);end
    bounded=~isempty(body) && all(isfinite(body),'all');
    rolling=false;
    vxBlend=cfg.model.kinematicSpeedRange(2);
    kinRate=vxBlend*tan(cfg.outputFeedback.steeringMaximum)/cfg.vehicle.wheelbase;
    vmax=runtime.observerDesign.operatingDomain.egoSpeedMaximum;
    lateral=vmax;rate=cfg.model.yawRateMaximum;
    if bounded
        initialRate=max(abs(body(3,:)));
        rate=min(rate,max(initialRate,kinRate)+dt*limits.yawAcceleration);
        % The low-speed law relaxes toward lr*r_kin. The rolling law
        % contributes at most the tire acceleration plus the rotating-frame term.
        lateral=min(vmax,max(max(abs(body(2,:))),cfg.vehicle.lr*kinRate) ...
            +dt*(limits.acceleration+rate*vmax));
        forward=body(1,1)-dt*(limits.acceleration+rate*lateral);
        rolling=forward>vxBlend;
        if rolling
            rate=initialRate+dt*limits.yawAcceleration;
            speed=norm(max(abs(body(1:2,:)),[],2))+dt*limits.acceleration;
            lateral=min(lateral,max(abs(body(2,:)))+dt*(limits.acceleration+rate*speed));
        end
        cone=max(cfg.model.sideslipMaximum,atan2(lateral,max(0,forward)));
        runtime.observerDesign.yaw.courseModel.sideslipDomainMaximum=cone;
        runtime.positionErrorBound.design.yaw.courseModel.sideslipDomainMaximum=cone;
    end
    if ~rolling
        lag=cfg.model.kinematicLagSeconds;
        ay=(cfg.vehicle.lr*kinRate+lateral)/lag+vxBlend*rate;
        limits.acceleration=hypot(limits.acceleration,ay);
        limits.yawAcceleration=max(limits.yawAcceleration,(kinRate+rate)/lag);
    end
    % Straight longitudinal motion is an invariant subspace of both bicycle
    % laws for every admissible tire scale. An exact initial pose supplies
    % this additional constraint until a nonzero steering input is applied.
    if ~isempty(knownInitialEgo) && all(knownInitialEgo(5:6)==0)
        runtime.straightHeading=knownInitialEgo(3);
    elseif input(1)~=0 && isfield(runtime,'straightHeading')
        runtime=rmfield(runtime,'straightHeading');
    end
    increment=[];measuredLimits=limits;
    if ~isempty(prior) && isfield(runtime,'gyroFix')
        h=y.time-prior.time;gyro=runtime.gyroFix;noise=cfg.outputFeedback.noiseBounds(3);
        increment=[h*(gyro.rate+frame.yawRateMeasured)/2;noise*h+limits.yawAcceleration*h^2/4];
        if rolling
            measuredLimits=localRollingInterval(prior.body,gyro.rate,frame.yawRateMeasured, ...
                noise,input,h,limits,cfg,runtime.observerDesign.egoModel.parameterUncertainty);
            increment(2)=noise*h+measuredLimits.yawAcceleration*h^2/4;
        end
        % If the whole hold is kinematic the yaw ODE has an exponential
        % kernel. The unknown forward speed enters only through the steering.
        vmax=runtime.observerDesign.operatingDomain.egoSpeedMaximum;
        rateMax=max(abs(prior.body(3,:)))+h*limits.yawAcceleration;
        change=h*(runtime.rollingLimits.acceleration+vmax*rateMax);
        slab=prior.body(1,:)+[-change,change];
        if slab(2)<=cfg.model.kinematicSpeedRange(1)
            mass=-cfg.model.kinematicLagSeconds*expm1(-h/cfg.model.kinematicLagSeconds);
            drive=sort(slab*tan(input(1))/cfg.vehicle.wheelbase);
            exact=[mass*gyro.rate+(h-mass)*mean(drive);mass*noise+(h-mass)*diff(drive)/2];
            if exact(2)<increment(2),increment=exact;end
        end
        arc=nrmmSet.yaw("propagate",gyro.orientation,increment(1),increment(2));
        bound=runtime.positionErrorBound;
        bound.orientationSet=nrmmSet.yaw("intersect",bound.orientationSet,arc);
        bound.yaw=nrmmSet.yaw("radiusAbout",bound.orientationSet,runtime.yawEstimate);
        runtime.positionErrorBound=bound;
    end
    runtime.positionErrorBound.holdBounds=limits;
    [runtime,output]=localStep(runtime,frame,true,knownInitialEgo,egoOutputOnly);
    if isfield(runtime,'straightHeading')
        noise=cfg.outputFeedback.noiseBounds;
        assert(abs(frame.yawRateMeasured)<=noise(3)+1e-9 && (input(1)~=0 || abs(frame.lateralAcceleration)<=noise(2)+1e-9), ...
            'onlineNrmmTrackingRuntime:inconsistentStraightMotion','The measured gyro or lateral acceleration contradicts straight motion.');
        output.egoYawRate=0;output.egoYawRateErrorBound=0;
        output.controllerStateErrorBound([3,5,6])=0;
        output.controllerErrorBound.bounds([3,5,6])=0;
        if isfield(output.controllerErrorBound,'generator')
            output.controllerErrorBound.generator([3,5,6],:)=0;
        end
    end
    orientation=output.egoInertialVelocitySet.orientation;
    runtime.gyroFix=struct('rate',output.egoYawRate,'orientation',orientation);
    output.heldYawIncrement=increment;output.measuredHoldBounds=measuredLimits;
    % input was applied on the interval ending at y.time. A command chosen
    % after this reading must not enter its correction.
    [runtime.rollingMomentum,output]=localRollingMomentum(prior,output,input,y.acceleration(:)-bias(3:4),cfg, ...
        runtime.positionErrorBound.holdBounds,runtime.observerDesign.egoModel.parameterUncertainty);
end

function limits=localRollingInterval(body,r0,r1,noise,u,h,limits,cfg,spread)
% Bound forces over the preceding measured hold, including the opposing
% front and rear moments. Each sweep intersects a known reachable slab.
    v=cfg.vehicle;tire=nonlinearBicycleModel.tireParameters(cfg);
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

function [next,output]=localRollingMomentum(prior,output,input,acceleration,cfg,holdBounds,spread)
    % S = vx + tan(delta)*Z, Z = (lr*vy + Iz*r/m)/L. Eliminating the two
    % lateral axle forces leaves drive, road load and a rotating-frame term.
    vehicle=cfg.vehicle;
    weights=[vehicle.lr,vehicle.Iz/vehicle.m]/(vehicle.lf+vehicle.lr);
    velocity=[output.egoBodyVelocity;output.egoYawRate];
    box=velocity+output.controllerStateErrorBound(4:6)*[-1,1];
    tire=nonlinearBicycleModel.tireParameters(cfg);
    if output.controllerErrorBound.available && all(isfinite(box),'all')
        % Longitudinal IMU force is monotone in speed, up to the bounded
        % front lateral tire projection, friction variation and sensor error.
        capacity=tire.longitudinalForceScale(:)/vehicle.m;
        drive=input(2)*([cos(input(1)),1]*capacity);
        noise=cfg.outputFeedback.noiseBounds(2);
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
    next=struct('time',output.stateTime,'body',box,'tangent',0,'momentum',box(1,:));
    if isempty(prior) || ~output.controllerErrorBound.available || ...
            any(~isfinite(prior.body),'all') || abs(input(1))>=pi/2
        if output.controllerErrorBound.available,output=localPublishBodyInterval(output,box,velocity);end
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
        output=localPublishBodyInterval(output,next.body,velocity);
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
    output=localPublishBodyInterval(output,next.body,velocity);
end

function output=localPublishBodyInterval(output,body,velocity)
    radii=max(abs(body(1:2,:)-velocity(1:2)),[],2);
    radii=min(radii,output.controllerStateErrorBound(4:5));
    output.controllerStateErrorBound(4:5)=radii;
    output.controllerErrorBound.bounds(4:5)=radii;
    output.egoBodyVelocityErrorBound=min(output.egoBodyVelocityErrorBound,norm(radii));
    if isfield(output.controllerErrorBound,'generator')
        G=output.controllerErrorBound.generator;
        rows=find(sum(abs(G(4:5,:)),2)>radii);
        if ~isempty(rows)
            % Retain the original joint projection on all untouched rows.
            G(rows+3,:)=0;added=zeros(6,numel(rows));added(rows+3,:)=diag(radii(rows));
            output.controllerErrorBound.generator=[G,added];
        end
    end
end

function [design,kernelDesign,settings,boundDesign,integrator]=localPointDesign(cfg,prepare)
% Both the point observer and its comparison system use the same synthesis.
    if nargin<2,prepare=false;end
    persistent previousKey target kernel integration bound nativeIntegrator
    key={cfg.target.observerDomain,cfg.target.rearAxleDistance,cfg.collision.encounterRangeMeters, ...
        cfg.outputFeedback.noiseBounds,cfg.outputFeedback.sensorPeriod};
    changed=~isequal(previousKey,key);
    if changed
        localAddProjectPaths();
        integration=estimatorControllerIntegrationConfig();
        observer=integration.observer;
        if ~isempty(cfg.target.observerDomain)
            for name=string(fieldnames(cfg.target.observerDomain)).'
                observer.target.domain.(name)=cfg.target.observerDomain.(name);
            end
        end
        observer.target.domain.rearAxleDistance=cfg.target.rearAxleDistance;
        observer.target.domain.relativePositionMaximum=cfg.collision.encounterRangeMeters;
        observer.runtime.samplePeriod=cfg.outputFeedback.sensorPeriod;
        noise=cfg.outputFeedback.noiseBounds;
        observer.measurement.gps.positionNoiseMaximum=noise(1);
        observer.measurement.imu.noiseMaximum=noise(2);
        observer.measurement.gyroscope.noiseMaximum=noise(3);
        observer.measurement.radar.noiseMaximum=noise(4);
        synthesis=synthesizeNrmmObserverGains(observer);
        target=synthesis.target;
        target.observerPoles=roots([1,reshape(target.innovationGains,1,3)]);
        bound=struct('target',target,'velocity',struct('gain',0),'coupling',struct('targetVelocityCoupling',0));
        domain=target.domain;
        if isfield(domain,'regularizationSpeedMinimum')
            domain.speedMinimum=domain.regularizationSpeedMinimum;
            domain=rmfield(domain,'regularizationSpeedMinimum');
        end
        kernel=struct('velocity',struct('gain',1),'position',struct('gain',1), ...
            'target',struct('innovationGains',target.innovationGains,'domain',domain), ...
            'yaw',struct('correctionBandwidth',1,'courseModel',struct( ...
            'rearAxleDistance',1,'sideslipDomainMaximum',0)));
        previousKey=key;
    end
    if changed || prepare
        % Resolve the implementation at preparation or design change, before
        % the sensor loop. A saved handle does not search the MATLAB path.
        nativeIntegrator=localObserverIntegrator(true);
    end
    design=target;kernelDesign=kernel;settings=integration;boundDesign=bound;integrator=nativeIntegrator;
end

function [track,motion]=localTargetPoint(track,time,position,egoHeading,cfg,relativeHeading,positionErrorRadius)
    if nargin<6 || isempty(relativeHeading),relativeHeading=NaN;end
    if nargin<7 || isempty(positionErrorRadius),positionErrorRadius=cfg.outputFeedback.noiseBounds(4);end
    [design,kernel,settings,bound,integrator]=localPointDesign(cfg);
    [track,motion]=localTargetSample(track,time,position,egoHeading,cfg,relativeHeading, ...
        positionErrorRadius,design,kernel,settings,bound,integrator);
end

function [track,motion]=localTargetSample(track,time,position,egoHeading,~,relativeHeading,radius, ...
        design,kernel,settings,~,integrator)
    domain=design.domain;
    seen=~isempty(position);motion=[];
    if isempty(track) || ~isfield(track,'generators') || track.detections==0 || ...
            (seen && time-track.lastReturn>settings.sensor.radar.maximumTrackCoastDuration)
        assert(seen,'onlineNrmmTrackingRuntime:missingFirstReturn','Radar must initialize a track.');
        position=reshape(position,2,1);
        limits=[domain.scalarAccelerationMaximum,domain.sideslipMaximum];
        track=struct('state',[position;zeros(4,1)],'time',time,'lastReturn',time, ...
            'errorBound',struct('targetComponents',[radius;domain.speedMaximum;domain.accelerationNormBound]), ...
            'initialized',false,'observableOrder',0,'heading',egoHeading,'detections',0,'restCompatible',false, ...
            'motionBounds',[-limits;limits],'positionBounds',position+[-radius,radius], ...
            'speedUpper',domain.speedMaximum,'velocityBounds',repmat([-domain.speedMaximum,domain.speedMaximum],2,1),'positionDisk',[position;radius], ...
            'acquiredAt',time,'lastReturnHeading',NaN,'center',[position,zeros(2)], ...
            'generators',[diag([radius,domain.speedMaximum,domain.accelerationNormBound]),zeros(3,33)], ...
            'clock',[[0,-limits(1);domain.speedMaximum,-limits(1);domain.speedMaximum,limits(1);0,limits(1)].',zeros(2,4)], ...
            'clockSize',4);
    end
    h=time-track.time;
    assert(h>=0,'onlineNrmmTrackingRuntime:nonmonotonicTime','Target samples must be time ordered.');
    if h>0 && track.observableOrder==3
        reference=track.state(1:2);
        measurement=struct('yawRate',0,'gnssVelocity',zeros(2,1),'bodyAcceleration',zeros(2,1), ...
            'radarDetectionAvailable',false,'correspondence',struct('rotationVector',[1;0]),'lateralVelocity',0);
        packed=[zeros(6,1);track.state;reference;0];
        count=max(1,ceil(h/settings.observer.runtime.integrationStepMaximum-1e-9));
        if isempty(integrator)
            [states,~]=nrmmObserverVectorField("integrate",packed,measurement,kernel,h/count,count);
        else
            [states,~]=integrator(packed,measurement,kernel,h/count,count);
        end
        track.state=states(7:12,end);
        if seen
            % Place the sampled integrator-chain error poles at exp(h*p_i)
            % for the synthesized continuous observer poles p_i.
            d=-expm1(h*design.observerPoles);
            pair=d(1)*d(2)+d(2)*d(3)+d(3)*d(1);triple=prod(d);
            gain=real([sum(d)-pair+triple;(pair-1.5*triple)/h;triple/h^2]);
            point=reshape(track.state,2,3);
            point=point+(reshape(position,2,1)-point(:,1))*gain.';
            track.state=point(:);
        end
    end
    % A column g represents one planar unit disk shared by p, v and a.
    % Only a bounded-dimensional enclosure of the present Cartesian jet is carried.
    center=track.center;G=track.generators;
    if h>0
        F=[1,h,h*h/2;0,1,h;0,0,1];
        speed=norm(center(:,2));velocityError=sum(abs(G(2,:)));
        clock=track.clock(:,1:track.clockSize);
        acceleration=track.motionBounds(:,1);
        if isfield(track,'movingAcceleration'),acceleration=track.movingAcceleration;end
        drive=max(abs(acceleration));
        speedUpper=min(domain.speedMaximum,min(track.speedUpper,speed+velocityError)+h*drive);
        turn=min(domain.yawRateMaximum,speedUpper*max(abs(sin(track.motionBounds(:,2))))/domain.rearAxleDistance);
        jerk=hypot(speedUpper*turn^2,3*drive*turn);
        remainder=jerk*[h^3/6;h*h/2;h];
        if ~isempty(clock) && acceleration(1)<0 && ...
                min(clock(1,:)+h*clock(2,:))<=64*eps(max(1,speedUpper)) && speed<=velocityError+h*drive
            % A stopped member stays stopped. Only a still-moving clock
            % which can reach V=0 in this hold can jump in acceleration.
            remainder=remainder-acceleration(1)*[h*h/2;h;1];
        end
        center=center*F.';G=[F*G,diag(remainder)];
    end
    if seen
        position=reshape(position,2,1);
        if h>0
            % Any gain gives an enclosure. This gain minimizes the sum of
            % squared generator lengths after the current position correction.
            row=G(1,:);denominator=row*row.'+radius^2;
            if denominator>0
                gain=G*row.'/denominator;
                center=center+(position-center(:,1))*gain.';
                G=[G-gain*row,gain*radius];
            end
        end
        track.lastReturn=time;track.lastReturnHeading=egoHeading+relativeHeading;
        track.detections=track.detections+(h>0 || track.detections==0);
    end
    % Physical acceleration at the current instant also bounds the reset image.
    speedBound=min([domain.speedMaximum,track.speedUpper+h*domain.scalarAccelerationMaximum, ...
        norm(center(:,2))+sum(abs(G(2,:)))]);
    yawBound=min(domain.yawRateMaximum,speedBound*sin(domain.sideslipMaximum)/domain.rearAxleDistance);
    accelerationBound=min(domain.accelerationNormBound,hypot(domain.scalarAccelerationMaximum,speedBound*yawBound));
    if sum(abs(G(3,:)))>accelerationBound+norm(center(:,3))
        center(:,3)=0;G(3,:)=0;G=[G,[0;0;accelerationBound]];
    end
    % Enclose discarded directions by their coordinate supports.
    % Scale derivative rows by the integration interval when ordering columns.
    if size(G,2)>36
        dt=settings.observer.runtime.integrationStepMaximum;
        scores=sum(abs(G).*[1;dt;dt^2],1)-max(abs(G).*[1;dt;dt^2],[],1);
        [~,order]=sort(scores,'descend');
        G=[G(:,order(1:33)),diag(sum(abs(G(:,order(34:end))),2))];
    end
    radii=sum(abs(G),2)+64*eps(max([1;abs(center(:));abs(G(:))]));
    priorVelocity=track.velocityBounds;priorSpeed=track.speedUpper;
    track.center=center;track.generators=reshape(G,3,36);track.time=time;
    track.positionBounds=center(:,1)+[-radii(1),radii(1)];
    track.positionDisk=[NaN;NaN;Inf];
    if seen
        track.positionDisk=[position;radius];
        track.positionBounds=[max(track.positionBounds(:,1),position-radius),min(track.positionBounds(:,2),position+radius)];
    end
    % Transport the acquisition origin in the current ego gauge. On one
    % physical orbit its chord and elapsed clock constrain the present jet.
    elapsed=h;
    if ~isfield(track,'positionMoment') || ~isfield(track.positionMoment,'halfAgeSquared')
        elapsed=0;
        track.positionMoment=struct('point',center(:,1),'radius',radii(1),'extent',zeros(2,1), ...
            'age',0,'remainder',0,'halfAgeSquared',0);
        if seen,track.positionMoment.point=position;track.positionMoment.radius=radius;end
    end
    moment=track.positionMoment;
    if ~isfield(moment,'extent'),moment.extent=zeros(2,1);end
    movingAcceleration=track.motionBounds(:,1);
    if isfield(track,'movingAcceleration')
        movingAcceleration=[max(movingAcceleration(1),track.movingAcceleration(1)); ...
            min(movingAcceleration(2),track.movingAcceleration(2))];
    end
    drive=max(abs(movingAcceleration));
    speedPath=min(domain.speedMaximum,priorSpeed+h*drive);
    turnPath=min(domain.yawRateMaximum,speedPath*max(abs(sin(track.motionBounds(:,2))))/domain.rearAxleDistance);
    accelPath=min(domain.accelerationNormBound,hypot(drive,speedPath*turnPath));
    ageIncrement=moment.age*elapsed+elapsed^2/2;
    moment.remainder=moment.remainder+ageIncrement*accelPath;
    moment.halfAgeSquared=moment.halfAgeSquared+ageIncrement;
    moment.age=moment.age+elapsed;
    velocity=center(:,2);velocityRadius=radii(2);
    if ~isfield(track,'courseArc'),track.courseArc=[0;pi];end
    track.courseArc(2)=min(pi,track.courseArc(2)+turnPath*h);
    arcStrip=[];chordDirection=0;chordHalfWidth=pi;
    if seen && moment.age>0
        positionError=radius+moment.radius+norm(moment.extent);
        diskRadius=(positionError+moment.remainder)/moment.age;
        diskCenter=(position-moment.point)/moment.age;
        displacement=position-moment.point;lengthChord=norm(displacement);
        axis=[cos(egoHeading);sin(egoHeading)];local=[axis,[-axis(2);axis(1)]].'*displacement;
        half=moment.extent+radius+moment.radius;
        corners=complex(local(1),local(2))+complex(half(1)*[-1,1,1,-1],half(2)*[-1,-1,1,1]);
        lower=max([0,lengthChord-positionError,norm(max(0,abs(local)-half))]);
        upper=min(lengthChord+positionError,max(abs(corners)));
        totalTurn=domain.yawRateMaximum*(time-track.acquiredAt);
        if totalTurn<pi
            % Project the path integral on the bisector of its course arc.
            % On a still-moving member its mean travel is age*V-halfAgeSquared*A.
            chordFactor=1;
            if totalTurn>0,chordFactor=sin(totalTurn/2)/(totalTurn/2);end
            arcStrip=[lower,upper/chordFactor]/moment.age;
            clockNormal=[1,-moment.halfAgeSquared/moment.age];
        end
        if lower>0 && totalTurn<=pi
            % Every forward chord ends within half the total turn of the
            % final course. Their positive weighted sum lies in that cone.
            course=atan2(displacement(2),displacement(1));halfWidth=pi;
            if lengthChord>positionError,halfWidth=asin(positionError/lengthChord);end
            if any(abs(local)>half)
                offsets=angle(corners*exp(-1i*(course-egoHeading)));
                width=(max(offsets)-min(offsets))/2;
                if width<halfWidth
                    course=course+(max(offsets)+min(offsets))/2;halfWidth=width;
                end
            end
            chordDirection=course;
            chordHalfWidth=halfWidth;
            halfWidth=halfWidth+totalTurn/2;
            halfWidth=min(pi,halfWidth);
            old=track.courseArc;
            if old(2)>=pi
                track.courseArc=[course;halfWidth];
            else
                offset=atan2(sin(course-old(1)),cos(course-old(1)));
                % When the intersection crosses the angle cut it can have
                % two components. Keep an enclosing parent arc in that case.
                if abs(offset)+old(2)+halfWidth<2*pi
                    lo=max(-old(2),offset-halfWidth);
                    hi=min(old(2),offset+halfWidth);
                    if lo<=hi,track.courseArc=[old(1)+(lo+hi)/2;(hi-lo)/2];end
                elseif halfWidth<old(2)
                    track.courseArc=[course;halfWidth];
                end
            end
        end
        resolved=norm(velocity)>velocityRadius;
        diskResolved=norm(diskCenter)>diskRadius;
        if (diskResolved && ~resolved) || (diskResolved==resolved && diskRadius<velocityRadius)
            velocity=diskCenter;
            velocityRadius=diskRadius;
        end
    end
    track.positionMoment=moment;
    track.velocityDisk=[velocity;velocityRadius];
    growth=domain.accelerationNormBound*h;
    track.velocityBounds=[max(center(:,2)-radii(2),priorVelocity(:,1)-growth), ...
        min(center(:,2)+radii(2),priorVelocity(:,2)+growth)];
    track.speedUpper=min([domain.speedMaximum,norm(center(:,2))+radii(2),norm(velocity)+velocityRadius, ...
        priorSpeed+domain.scalarAccelerationMaximum*h]);
    % The moving NRMM has V'=A and A'=0. Maintain their joint enclosure
    % in current coordinates, with the Cartesian velocity norm as output.
    track.velocityBounds=[max(track.velocityBounds(:,1),velocity-velocityRadius), ...
        min(track.velocityBounds(:,2),velocity+velocityRadius)];
    % Keep the joint position-velocity projections through the radar correction.
    courseWidth=min(pi,track.courseArc(2)+turnPath*h);
    direction=[cos(track.courseArc(1));sin(track.courseArc(1))];
    component=min(1,abs(direction)+2*sin(courseWidth/2));
    componentAcceleration=min(accelPath,drive*component+speedPath*turnPath*flipud(component));
    track=localMotionStrips(track,h,componentAcceleration,domain,settings);
    nearest=max(0,max(track.velocityBounds(:,1),-track.velocityBounds(:,2)));
    farthest=max(abs(track.velocityBounds),[],2);
    track.speedUpper=min(track.speedUpper,norm(farthest));
    lo=max([0,norm(nearest),norm(velocity)-velocityRadius,norm(center(:,2))-radii(2)]);hi=track.speedUpper;
    polygon=track.clock(:,1:track.clockSize);
    stopped=track.restCompatible || time==track.acquiredAt;
    if ~isempty(polygon)
        polygon(1,:)=polygon(1,:)+h*polygon(2,:);
        stopped=stopped || min(polygon(1,:))<=64*eps(max(1,hi));
        polygon=localSpeedCut(localSpeedCut(polygon,lo,1),hi,-1);
        if ~isempty(arcStrip)
            polygon=localSpeedCut(localSpeedCut(polygon,arcStrip(1),1,clockNormal),arcStrip(2),-1,clockNormal);
        end
    end
    stopped=stopped && lo<=64*eps(max(1,hi));
    if isempty(polygon) && ~stopped
        track.motionBounds(:,1)=[Inf;-Inf];return
    end
    if size(polygon,2)>8
        % Enclose the current polygon by a parallelogram in its principal axes.
        middle=mean(polygon,2);delta=polygon-middle;
        [basis,~]=eig(delta*delta.');
        local=basis.'*delta;left=min(local,[],2);right=max(local,[],2);
        polygon=middle+basis*[left(1),right(1),right(1),left(1);left(2),left(2),right(2),right(2)];
    end
    count=size(polygon,2);track.clock(:)=0;track.clock(:,1:count)=polygon;
    track.clockSize=count;
    guard=64*eps(max([1;abs(polygon(:))]));
    if ~isempty(polygon)
        track.movingAcceleration=[max(movingAcceleration(1),min(polygon(2,:))-guard); ...
            min(movingAcceleration(2),max(polygon(2,:))+guard)];
        % A stopped member retains the physical acceleration parameter it
        % had on arrival. Only its future travel is identically zero.
        if ~stopped,track.motionBounds(:,1)=track.movingAcceleration;end
        track.speedUpper=min(track.speedUpper,max(0,max(polygon(1,:))+guard));
    else
        track.speedUpper=0;
    end
    if time-track.lastReturn>settings.sensor.radar.maximumTrackCoastDuration
        track.initialized=false;return
    end
    moving=norm(velocity)>velocityRadius;
    yawMeasured=seen && isfinite(relativeHeading);
    track.restCompatible=stopped;
    if yawMeasured,track.heading=atan2(sin(track.lastReturnHeading),cos(track.lastReturnHeading));end
    if track.observableOrder<3
        track.state=center(:);track.state(3:4)=velocity;
        % On a resolved moving arc the three Cartesian blocks are the
        % position and its first two derivatives. Each distinct current
        % output adds one independent row of the local quadratic jet.
        if ~moving && track.courseArc(2)>=pi/2
            track.observableOrder=0;
        elseif seen && h>0
            track.observableOrder=min(3,track.observableOrder+1);
        end
    end
    if ~track.initialized
        % A measured body heading also resolves the footprint of a slow
        % track. Three distinct returns supply the quadratic Cartesian jet
        % even when the bounded velocity disk still contains zero. All
        % compatible moving and absorbed clocks remain in the enclosure.
        headingReady=yawMeasured && (track.speedUpper<domain.speedMaximum || track.detections>=3);
        if track.observableOrder<3 && ~headingReady,return;end
        track.initialized=true;
    end
    % Express the same enclosure about the high-gain point estimate.
    track.errorBound.targetComponents=radii+vecnorm(center-reshape(track.state,2,3)).';
    track.errorBound.targetComponents(2)=min(track.errorBound.targetComponents(2), ...
        norm(velocity-track.state(3:4))+velocityRadius);
    if moving
        parameters=nrmmControllerErrorBounds("targetParameters",velocity,center(:,3),velocityRadius,radii(3),0);
        A=dot(velocity,center(:,3))/norm(velocity);
        a=A+[-1;1]*parameters.speedRateErrorBound;
        speedLower=norm(velocity)-velocityRadius;
        curvatureLimit=domain.yawRateMaximum/speedLower;
        curvature=[max(-curvatureLimit,parameters.curvatureInterval(1)); ...
            min(curvatureLimit,parameters.curvatureInterval(2))];
        b=asin(max(-1,min(1,domain.rearAxleDistance*curvature)));
        track.motionBounds=[max(track.motionBounds(1,:),[a(1),b(1)]); ...
            min(track.motionBounds(2,:),[a(2),b(2)])];
    end
    if moving && chordHalfWidth<pi
        % On a circular arc, kappa*chordLength equals twice the sine of
        % the signed angle from the chord to the final velocity. The line
        % limit gives zero. Both quantities are expressed in the same axes.
        course=track.courseArc(1);courseWidth=track.courseArc(2);
        velocityWidth=asin(min(1,velocityRadius/norm(velocity)));
        if velocityWidth<courseWidth
            course=atan2(velocity(2),velocity(1));courseWidth=velocityWidth;
        end
        angleOffset=course-chordDirection;
        halfWidth=min(pi,courseWidth+chordHalfWidth);
        % The sine reaches its extrema at +/- pi/2 modulo a full turn.
        offsets=angleOffset+[pi/2;-pi/2];
        distances=max(0,abs(atan2(sin(offsets),cos(offsets)))-halfWidth);
        sineBounds=[-1;1].*cos(distances);
        curvature=2*sineBounds./[lower,upper];
        beta=asin(max(-1,min(1,domain.rearAxleDistance*[min(curvature(:));max(curvature(:))])));
        track.motionBounds(:,2)=[max(track.motionBounds(1,2),beta(1)-64*eps); ...
            min(track.motionBounds(2,2),beta(2)+64*eps)];
    end
    if any(track.motionBounds(1,:)>track.motionBounds(2,:)),return;end
    ego=struct('bodyVelocity',zeros(2,1),'yawRate',0);
    [~,estimate]=nrmmObserverVectorField("targetDerivative",track.state,ego,kernel.target.domain);
    if yawMeasured
        track.heading=atan2(sin(track.lastReturnHeading),cos(track.lastReturnHeading));
    elseif moving && estimate.targetSpeed>0
        track.heading=estimate.targetRelativeHeading;
    elseif track.courseArc(2)<pi/2
        track.heading=track.courseArc(1)-mean(track.motionBounds(:,2));
    end
    motion=[track.heading;estimate.targetSpeed;estimate.targetScalarAcceleration;estimate.targetSideslip];
    if stopped
        % Rest is an admissible nominal member. The speed and parameter
        % enclosures still carry compatible moving members to the PCBF.
        motion(2:4)=0;
    end
end

function track=localMotionStrips(track,h,acceleration,domain,settings)
    % Each column encloses the current two-vector p-tau*v. For one hold
    % it propagates from p-(tau-h)*v, plus the integral of (h-s-tau)*a.
    p=track.positionBounds;v=track.velocityBounds;
    if ~isfield(track,'motionStrips')
        dt=settings.observer.runtime.samplePeriod;
        horizon=settings.sensor.radar.maximumTrackCoastDuration;
        if domain.scalarAccelerationMaximum>0,horizon=domain.speedMaximum/domain.scalarAccelerationMaximum;end
        levels=max(0,ceil(log2(horizon/dt)));
        tau=dt*unique([0,1,2,3,2.^(0:levels)]);
        track.motionStrips=struct('tau',tau,'center',mean(p,2)-mean(v,2)*tau, ...
            'width',diff(p,1,2)/2+diff(v,1,2)/2*tau);
        return
    end
    strips=track.motionStrips;tau=strips.tau;
    query=max(0,tau-h);
    % Interpolate enclosing supports, not the physical realizations. Both
    % neighboring strips contain the same p and v with positive weights.
    left=sum(query>=tau.',1);left=min(left,numel(tau)-1);
    fraction=(query-tau(left))./(tau(left+1)-tau(left));
    center=strips.center(:,left).*(1-fraction)+strips.center(:,left+1).*fraction;
    width=strips.width(:,left).*(1-fraction)+strips.width(:,left+1).*fraction;
    % Only tau >= h is needed to correct velocity. Shorter covectors are
    % rebuilt from the new measurement and corrected velocity rectangle.
    usable=tau>=h & tau>0;
    width(:,usable)=width(:,usable)+acceleration*(h*(tau(usable)-h/2));
    guard=128*eps(max(1,abs(center)+width));
    width=width+guard;
    if any(usable)
        lower=max((p(:,1)-center(:,usable)-width(:,usable))./tau(usable),[],2);
        upper=min((p(:,2)-center(:,usable)+width(:,usable))./tau(usable),[],2);
        v=[max(v(:,1),lower),min(v(:,2),upper)];
    end
    assert(all(v(:,1)<=v(:,2)),'onlineNrmmTrackingRuntime:inconsistentTargetVelocity', ...
        'The current target position and propagated velocity strips are disjoint.');
    low=p(:,1)-v(:,2)*tau;high=p(:,2)-v(:,1)*tau;
    low(:,usable)=max(low(:,usable),center(:,usable)-width(:,usable));
    high(:,usable)=min(high(:,usable),center(:,usable)+width(:,usable));
    track.velocityBounds=v;
    track.motionStrips=struct('tau',tau,'center',(high+low)/2,'width',(high-low)/2);
end

function result=localSpeedCut(polygon,limit,orientation,normal)
    % Clip a convex clock polygon by a measured linear functional.
    if isempty(polygon),result=polygon;return;end
    if nargin<4,projection=polygon(1,:);else,projection=normal*polygon;end
    tolerance=64*eps(max([1;abs(limit);abs(projection(:))]));
    limit=limit-orientation*tolerance;
    inside=orientation*(projection-limit)>=0;
    if all(inside),result=polygon;return;end
    result=zeros(2,2*size(polygon,2));count=0;previous=size(polygon,2);
    for j=1:size(polygon,2)
        if inside(j)~=inside(previous)
            fraction=(limit-projection(previous))/(projection(j)-projection(previous));
            count=count+1;result(:,count)=polygon(:,previous)+fraction*(polygon(:,j)-polygon(:,previous));
        end
        if inside(j),count=count+1;result(:,count)=polygon(:,j);end
        previous=j;
    end
    result=result(:,1:count);
end

function runtime = localResetTarget(runtime,physicalState)
% localResetTarget Reinitialize the acquired target without changing ego states.
    validateattributes(physicalState,{'double'},{'vector','numel',6,'finite','real'});
    physicalState = physicalState(:);
    runtime.targetState = physicalState;
    runtime.targetOutputPredictor = physicalState(1:2);
    runtime.lastRadarTime = NaN;
    runtime.positionErrorBound = nrmmPositionErrorBound("reset", ...
        runtime.positionErrorBound,localBoundState(localPackState(runtime)));
    audit = localOperatingDomainAudit(localPackState(runtime),runtime,"track-reset");
    runtime.lastIntervalDomainAudit = audit;
    runtime.estimatedDomainAudit = localMergeDomainAudits( ...
        runtime.estimatedDomainAudit,audit);
    runtime.lastIntervalTargetCertifiedSpeedDomainValid = audit.speedValid;
    runtime.targetCertifiedSpeedDomainValid = ...
        runtime.targetCertifiedSpeedDomainValid && audit.speedValid;
    runtime.minimumReconstructedTargetSpeed = min( ...
        runtime.minimumReconstructedTargetSpeed,audit.minimumTargetSpeed);
end

function runtime = localInitialize(cfg, options, observerDesign)
    localAddProjectPaths();
    if nargin < 1 || isempty(cfg)
        cfg = nrmmTrackingConfig();
    end
    if nargin < 2 || isempty(options)
        options = struct();
    end
    if nargin < 3 || isempty(observerDesign)
        observerDesign = synthesizeNrmmObserverGains(cfg);
    end

    samplePeriod = cfg.runtime.samplePeriod;
    integrationStepMaximum = cfg.runtime.integrationStepMaximum;
    validateattributes(samplePeriod, {'double'}, ...
        {'real', 'scalar', 'finite', 'positive'}, mfilename, ...
        'cfg.runtime.samplePeriod');
    validateattributes(integrationStepMaximum, {'double'}, ...
        {'real', 'scalar', 'finite', 'positive'}, mfilename, ...
        'cfg.runtime.integrationStepMaximum');
    integration = localIntegrationSettings(samplePeriod,integrationStepMaximum,observerDesign);
    integrationSubstepCount = integration.substepCount;
    integrationStep = samplePeriod/integrationSubstepCount;

    initialTime = localOptionFiniteScalar(options, "initialTime", 0.0);
    egoPosition = localRequiredOptionVector( ...
        options, "egoInitialPosition", 2);
    egoYaw = 0.0;
    if isfield(options,"egoInitialYaw") && ~isempty(options.egoInitialYaw)
        egoYaw = localWrapToPi(localRequiredOptionScalar(options,"egoInitialYaw"));
    end
    egoBodyVelocity = localRequiredOptionVector( ...
        options, "egoInitialBodyVelocity", 2);
    targetState = localInitialTarget(options);
    targetIdentifier = localTargetIdentifier(options);

    runtime = struct( ...
        "observerDesign", observerDesign, ...
        "samplePeriod", samplePeriod, ...
        "integrationStep", integrationStep, ...
        "integrationSubstepCount", integrationSubstepCount, ...
        "integrationSettings", integration, ...
        "currentTime", initialTime, ...
        "yawEstimate", egoYaw, ...
        "bodyVelocityEstimate", egoBodyVelocity, ...
        "positionEstimate", egoPosition, ...
        "gnssPositionPredictor", egoPosition, ...
        "targetState", targetState, ...
        "targetOutputPredictor", targetState(1:2), ...
        "targetIdentifier", targetIdentifier, ...
        "lastInputSampleTime", NaN, ...
        "lastGnssTime", NaN, ...
        "lastImuTime", NaN, ...
        "lastGyroscopeTime", NaN, ...
        "lastRadarTime", NaN, ...
        "targetCertifiedSpeedDomainValid", true, ...
        "minimumReconstructedTargetSpeed", Inf, ...
        "lastIntervalTargetCertifiedSpeedDomainValid", true);
    rotation=[cos(egoYaw),-sin(egoYaw);sin(egoYaw),cos(egoYaw)];
    velocity=rotation*egoBodyVelocity;
    velocityRadius=observerDesign.operatingDomain.egoSpeedMaximum+norm(velocity);
    if isfield(options,"initialErrorBounds") && ~isempty(fieldnames(options.initialErrorBounds))
        initialBound=options.initialErrorBounds;
        velocityRadius=initialBound.bodyVelocity+2*norm(egoBodyVelocity)*sin(initialBound.yaw/2);
    end
    if isfield(options,"inertialVelocityInitialization")
        initialization=options.inertialVelocityInitialization;
        velocity=initialization.value;
        velocityRadius=initialization.radius;
    end
    runtime.positionVelocity=nrmmObserverVectorField("positionVelocity", "initialize",egoPosition,velocity, ...
        observerDesign.sensors.positionNoiseMaximum,velocityRadius,samplePeriod, ...
        observerDesign.positionVelocity.bandwidth);
    runtime.positionVelocity.initialPositionPending=true;
    initialAudit = localOperatingDomainAudit( ...
        localPackState(runtime), runtime, "initialization");
    runtime.estimatedDomainAudit = initialAudit;
    runtime.lastIntervalDomainAudit = initialAudit;
    runtime.targetCertifiedSpeedDomainValid = initialAudit.speedValid;
    runtime.minimumReconstructedTargetSpeed = initialAudit.minimumTargetSpeed;
    runtime.lastIntervalTargetCertifiedSpeedDomainValid = ...
        initialAudit.speedValid;
    prior = struct();
    if isfield(options,"initialErrorBounds")
        prior = options.initialErrorBounds;
    end
    runtime.positionErrorBound = nrmmPositionErrorBound("initialize", ...
        observerDesign,cfg,localBoundState(localPackState(runtime)),initialTime,prior);

end

function settings = localIntegrationSettings(samplePeriod,requestedStep,design)
% Test the exact sampled, straight, constant-velocity error map before running.
% Between radar resets r = yPredictor - rhoHat obeys r' = -l1*r, while
% e' = N*e - L*r and r(0) = e_rho(0). Instability of this admissible nominal
% case is sufficient to reject the sample period. Passing this necessary
% check is not a nonlinear or dropout stability certificate.
    gains = design.target.innovationGains(:);
    generator = zeros(4);
    generator(1,2) = 1;
    generator(2,3) = 1;
    generator(1:3,4) = -gains;
    generator(4,4) = -gains(1);
    transition = expm(samplePeriod*generator);
    sampledMap = transition(1:3,:)*[eye(3);1,0,0];
    spectralRadius = max(abs(eig(sampledMap)));
    if ~isfinite(spectralRadius) || spectralRadius >= 1
        error('onlineNrmmTrackingRuntime:unstableSamplePeriod', ...
            'The radar sample period %.9g s destabilizes the nominal sampled observer (radius %.9g).', ...
            samplePeriod,spectralRadius);
    end
    % Resolve the fastest correction/rotation time scale with at least two
    % RK4 substeps per time constant. The requested maximum is an upper
    % limit, not permission to take an unstable explicit integration step.
    lipschitz = design.target.lipschitzCertificate;
    fastestRate = max([design.velocity.gain,design.position.gain, ...
        design.yaw.correctionBandwidth,gains(1),sqrt(gains(2)),nthroot(gains(3),3)]) ...
        +design.operatingDomain.egoYawRateMaximum+design.sensors.gyroscopeNoiseMaximum ...
        +lipschitz.phiAcceleration+sqrt(lipschitz.phiVelocity);
    safeStep = min(requestedStep,.5/fastestRate);
    count = max(1,ceil(samplePeriod/safeStep));
    settings = struct('requestedStepMaximum',requestedStep,'rateLimitedStepMaximum',.5/fastestRate, ...
        'substepCount',count,'nominalSampledSpectralRadius',spectralRadius, ...
        'scope',"Necessary nominal sampling check and gain-aware RK4 resolution; no nonlinear digital certificate");
end

function [runtime, output] = localStep(runtime, frame, publishCurrent, knownInitialEgo, egoOutputOnly)
    if nargin<3,publishCurrent = false;end
    if nargin<4,knownInitialEgo=[];end
    if nargin<5,egoOutputOnly=false;end
    observerInput = localSynchronizedInput(frame, runtime, knownInitialEgo);

    runtime.positionVelocity=observerInput.positionVelocity;
    runtime.gnssPositionPredictor = observerInput.gnssPosition;
    if observerInput.radarDetectionAvailable
        runtime.targetOutputPredictor = observerInput.radarRelativePosition;
    end
    runtime.positionErrorBound = nrmmPositionErrorBound("measure", ...
        runtime.positionErrorBound,observerInput, ...
        localBoundState(localPackState(runtime)));
    if publishCurrent
        outputRuntime = localRecordMeasurementTimes(runtime,observerInput);
        outputRuntime.currentTime = observerInput.time;
        if isfield(runtime,'straightHeading')
            % Publish all point and enclosure coordinates from the same
            % constrained current state, including the joint snapshot.
            outputRuntime.yawEstimate=runtime.straightHeading;
            outputRuntime.bodyVelocityEstimate(2)=0;
            outputRuntime.positionErrorBound.yaw=0;
            outputRuntime.positionErrorBound.orientationSet=nrmmSet.yaw("initialize",runtime.straightHeading,0);
        end
        if egoOutputOnly
            % The PCBF consumes this ego generator directly. Its target
            % observer receives radar separately and never reads the auxiliary
            % target state of this GNSS/IMU observer.
            output=struct('stateTime',outputRuntime.currentTime,'egoPositionInertial',outputRuntime.positionEstimate, ...
                'egoBodyVelocity',outputRuntime.bodyVelocityEstimate,'egoYaw',outputRuntime.yawEstimate, ...
                'egoYawRate',observerInput.yawRate,'targetEstimate',[], ...
                'egoInertialVelocitySet',struct('orientation',outputRuntime.positionErrorBound.orientationSet));
            output=nrmmControllerErrorBounds("publish",output,outputRuntime.positionErrorBound,observerInput,outputRuntime.observerDesign);
        else
            output = localOutput(outputRuntime,observerInput);
        end
    end
    runtime.positionVelocity=nrmmObserverVectorField("positionVelocity", "predict",runtime.positionVelocity, ...
        observerInput.bodyAcceleration,runtime.yawEstimate,runtime.positionErrorBound.yaw, ...
        runtime.observerDesign,runtime.positionErrorBound.holdBounds);
    [state, intervalAudit, runtime.positionErrorBound] = localRungeKuttaInterval( ...
        localPackState(runtime), observerInput, runtime, ~egoOutputOnly);
    [runtime.bodyVelocityEstimate, ...
        runtime.positionEstimate, runtime.gnssPositionPredictor, ...
        runtime.targetState, runtime.targetOutputPredictor, runtime.yawEstimate] = ...
        localUnpackState(state);
    if egoOutputOnly
        % The separate, unmeasured auxiliary target has no role in the
        % active target observer. Mark its optional sampled audit unavailable.
        runtime.estimatedDomainAudit.estimatedStateChecked=false;
        runtime.estimatedDomainAudit.valid=false;
        runtime.estimatedDomainAudit.speedValid=false;
        runtime.lastIntervalDomainAudit=runtime.estimatedDomainAudit;
        runtime.minimumReconstructedTargetSpeed=NaN;
        runtime.targetCertifiedSpeedDomainValid=false;
        runtime.lastIntervalTargetCertifiedSpeedDomainValid=false;
    else
        runtime.targetCertifiedSpeedDomainValid = ...
            runtime.targetCertifiedSpeedDomainValid ...
            && intervalAudit.speedValid;
        runtime.minimumReconstructedTargetSpeed = min( ...
            runtime.minimumReconstructedTargetSpeed, ...
            intervalAudit.minimumTargetSpeed);
        runtime.lastIntervalTargetCertifiedSpeedDomainValid = ...
            intervalAudit.speedValid;
        runtime.estimatedDomainAudit = localMergeDomainAudits( ...
            runtime.estimatedDomainAudit, intervalAudit);
        runtime.lastIntervalDomainAudit = intervalAudit;
    end
    runtime.currentTime = observerInput.time+runtime.samplePeriod;
    runtime.positionErrorBound.time = runtime.currentTime;
    runtime = localRecordMeasurementTimes(runtime, observerInput);
    if nargout>1 && ~publishCurrent,output = localOutput(runtime, observerInput);end
end

function output = localCurrentOutput(runtime, frame)
    observerInput = localSynchronizedInput(frame, runtime);
    outputRuntime = localRecordMeasurementTimes(runtime, observerInput);
    % localSynchronizedInput already verifies that these timestamps denote
    % the same sample within floating-point grid tolerance. Publish using
    % the accepted sensor timestamp so a fresh gyro is not assigned a tiny
    % positive age and consequently the full rate-domain uncertainty.
    outputRuntime.currentTime = observerInput.time;
    boundState = localBoundState(localPackState(runtime));
    if observerInput.radarDetectionAvailable
        boundState.radarPredictor = observerInput.radarRelativePosition;
    end
    outputRuntime.positionErrorBound = nrmmPositionErrorBound("measure", ...
        runtime.positionErrorBound,observerInput,boundState);
    output = localOutput(outputRuntime, observerInput);
end

function integrator=localObserverIntegrator(refresh)
    persistent selected resolved
    if isempty(resolved) || refresh
        selected=[];
        if exist('nrmmObserverIntegrationKernelV2Mex','file')==3
            selected=@nrmmObserverIntegrationKernelV2Mex;
        end
        resolved=true;
    end
    integrator=selected;
end

function [nextState, intervalAudit, positionErrorBound] = localRungeKuttaInterval( ...
        state, observerInput, runtime, auditRequested)
    nextState = state;
    intervalAudit = [];
    if auditRequested
        intervalAudit=localOperatingDomainAudit(nextState,runtime,"interval-start",observerInput);
    end
    step = runtime.integrationStep;
    positionErrorBound = runtime.positionErrorBound;
    design = runtime.observerDesign;
    kernelDesign = struct("velocity",struct("gain",design.velocity.gain), ...
        "position",struct("gain",design.position.gain), ...
        "target",struct("innovationGains",design.target.innovationGains,"domain",design.target.domain), ...
        "yaw",struct("correctionBandwidth",design.yaw.correctionBandwidth,"courseModel", ...
        struct("rearAxleDistance",design.yaw.courseModel.rearAxleDistance, ...
        "sideslipDomainMaximum",design.yaw.courseModel.sideslipDomainMaximum)));
    % The compiled kernel uses only the inverse floor, not the truth-domain
    % audit. Preserve its existing struct ABI and identical point dynamics.
    if isfield(design.target.domain,"regularizationSpeedMinimum")
        kernelDesign.target.domain = rmfield(design.target.domain,"regularizationSpeedMinimum");
        kernelDesign.target.domain.speedMinimum = design.target.domain.regularizationSpeedMinimum;
    end
    correspondence = observerInput.courseGeometry.correspondence;
    lateralVelocity = observerInput.courseGeometry.lateralMeasurement.center;
    if observerInput.courseGeometry.lateralMeasurement.source=="kinematic" || ~isfinite(lateralVelocity)
        lateralVelocity = NaN;
    end
    measurement = struct("yawRate",observerInput.yawRate,"gnssVelocity",observerInput.gnssVelocity, ...
        "bodyAcceleration",observerInput.bodyAcceleration, ...
        "radarDetectionAvailable",observerInput.radarDetectionAvailable, ...
        "correspondence",struct("rotationVector",correspondence.rotationVector), ...
        "lateralVelocity",lateralVelocity);
    integrator=localObserverIntegrator(false);
    if ~isempty(integrator)
        [states,firstDerivatives] = integrator(state,measurement,kernelDesign,step,runtime.integrationSubstepCount);
    else
        [states,firstDerivatives] = nrmmObserverVectorField("integrate",state,measurement,kernelDesign,step,runtime.integrationSubstepCount);
    end
    if ~auditRequested && positionErrorBound.velocityMeasurementSource=="force-balance" && ...
            isfinite(positionErrorBound.holdBounds.acceleration)
        positionErrorBound=nrmmPositionErrorBound("egoInterval",positionErrorBound,observerInput,states,firstDerivatives,step);
        nextState=states(:,end);
        return
    end
    for substepIdx = 1:runtime.integrationSubstepCount
        previousState = states(:,substepIdx);
        nextState = states(:,substepIdx+1);
        first = firstDerivatives(:,substepIdx);
        positionErrorBound = nrmmPositionErrorBound("advance",positionErrorBound, ...
            observerInput,localBoundState(previousState), ...
            localBoundState(nextState), ...
            localBoundState(first),step);
        if auditRequested
            substepAudit = localOperatingDomainAudit( ...
                nextState, runtime, ...
                "substep-" + string(substepIdx) + "-accepted", ...
                observerInput);
            intervalAudit = localMergeDomainAudits( ...
                intervalAudit, substepAudit);
        end
    end
end

function audit = localOperatingDomainAudit( ...
        state, runtime, location, observerInput)
% localOperatingDomainAudit Audit domain assumptions without gating.
%
% The audit records whether the estimated states and measured inputs lie
% inside the certified operating domain of the boundedness theorem. It is
% reporting only: the Lipschitz extension keeps the observer well defined
% outside the domain, so no rejection is performed.

    if nargin < 4
        observerInput = struct();
    end
    [bodyVelocity, ~, ~, targetState] = ...
        localUnpackState(state);
    design = runtime.observerDesign;
    domain = design.operatingDomain;
    targetDomain = design.target.domain;
    ego = struct("bodyVelocity", bodyVelocity, "yawRate", 0.0);
    tolerance = 128.0*eps(max(1.0, max(abs(state))));
    valid = true;
    speedValid = true;
    violationQuantities = strings(0, 1);
    violationLocations = strings(0, 1);
    [~, estimate] = nrmmObserverVectorField("targetDerivative",  ...
        targetState, ego, targetDomain);
    targetLabel = location+"-target";
    minimumTargetSpeed = estimate.targetSpeed;
    maximumTargetAcceleration = abs(estimate.targetScalarAcceleration);
    maximumTargetYawRate = abs(estimate.targetYawRate);
    relativePositionNorm = norm(estimate.relativePosition);
    maximumRelativePosition = relativePositionNorm;
    saturationObserved = estimate.saturationActive;
    [valid, speedValid, violationQuantities, violationLocations] = ...
        localAuditUpperAndLowerBound( ...
        estimate.targetSpeed, targetDomain.speedMinimum, ...
        targetDomain.speedMaximum, "targetSpeed", targetLabel, ...
        valid, speedValid, violationQuantities, ...
        violationLocations, tolerance);
    [valid, ~, violationQuantities, violationLocations] = ...
        localAuditUpperAndLowerBound( ...
        relativePositionNorm, 0.0, ...
        targetDomain.relativePositionMaximum, ...
        "relativePosition", targetLabel, valid, true, ...
        violationQuantities, violationLocations, tolerance);
    if estimate.saturationActive
        valid = false;
        violationQuantities = [violationQuantities; ...
            estimate.saturatedQuantities];
        violationLocations = [violationLocations; ...
            repmat(targetLabel, ...
                numel(estimate.saturatedQuantities), 1)];
    end

    egoSpeed = norm(bodyVelocity);
    [valid, ~, violationQuantities, violationLocations] = ...
        localAuditUpperAndLowerBound( ...
        egoSpeed, domain.egoSpeedMinimum, domain.egoSpeedMaximum, ...
        "egoSpeed", location, valid, true, ...
        violationQuantities, violationLocations, tolerance);

    courseDirectionMagnitude = Inf;
    measuredYawRateMagnitude = 0.0;
    if isfield(observerInput, "gnssVelocity")
        courseDirectionMagnitude = norm(observerInput.gnssVelocity);
        measuredYawRateMagnitude = abs(observerInput.yawRate);
        courseGeometry = observerInput.courseGeometry;
        courseDirectionValid = courseGeometry.correspondence.informative;
        courseKinematicInversionValid = courseGeometry.inversionValid;
        courseModelBoundsConsistent = courseGeometry.boundsConsistent;
        courseTrueSpeedLowerBound = courseGeometry.trueSpeedLowerBound;
        courseSideslipErrorMaximum = courseGeometry.sideslipErrorMaximum;
        [valid, ~, violationQuantities, violationLocations] = ...
            localAuditUpperAndLowerBound( ...
            measuredYawRateMagnitude, 0.0, ...
            domain.measuredYawRateMaximum, ...
            "measuredYawRate", location, valid, true, ...
            violationQuantities, violationLocations, tolerance);
    else
        courseDirectionValid = true;
        courseKinematicInversionValid = true;
        courseModelBoundsConsistent = true;
        courseTrueSpeedLowerBound = Inf;
        courseSideslipErrorMaximum = 0.0;
    end
    directionViolationQuantities = strings(0, 1);
    directionViolationLocations = strings(0, 1);
    if ~courseDirectionValid
        directionViolationQuantities(end+1, 1) = ...
            "courseDirectionMagnitude";
        directionViolationLocations(end+1, 1) = location;
    end

    audit = struct( ...
        "valid", valid, ...
        "speedValid", speedValid, ...
        "directionEndpointsValid", courseDirectionValid, ...
        "yawMeasurementAvailable", courseDirectionValid, ...
        "courseDirectionValid", courseDirectionValid, ...
        "courseKinematicInversionValid", ...
            courseKinematicInversionValid, ...
        "courseModelBoundsConsistent", ...
            courseModelBoundsConsistent, ...
        "minimumCourseTrueSpeedLowerBound", ...
            courseTrueSpeedLowerBound, ...
        "maximumCourseSideslipError", ...
            courseSideslipErrorMaximum, ...
        "headingCorrectionGatedByDirectionAudit", false, ...
        "minimumCourseDirectionMagnitude", courseDirectionMagnitude, ...
        "maximumMeasuredYawRate", measuredYawRateMagnitude, ...
        "minimumTargetSpeed", minimumTargetSpeed, ...
        "maximumTargetScalarAcceleration", maximumTargetAcceleration, ...
        "maximumTargetYawRate", maximumTargetYawRate, ...
        "maximumRelativePosition", maximumRelativePosition, ...
        "targetSaturationObserved", saturationObserved, ...
        "minimumEgoSpeed", egoSpeed, ...
        "maximumEgoSpeed", egoSpeed, ...
        "evaluationPointCount", 1, ...
        "violationQuantities", violationQuantities, ...
        "violationLocations", violationLocations, ...
        "directionViolationQuantities", directionViolationQuantities, ...
        "directionViolationLocations", directionViolationLocations, ...
        "estimatedStateChecked", true, ...
        "trueTrajectoryChecked", false);
end

function [valid, selectedBoundValid, quantities, locations] = ...
        localAuditUpperAndLowerBound( ...
        value, lowerBound, upperBound, quantity, location, ...
        valid, selectedBoundValid, quantities, locations, tolerance)
    within = value >= lowerBound-tolerance ...
        && value <= upperBound+tolerance;
    valid = valid && within;
    selectedBoundValid = selectedBoundValid && within;
    if ~within
        quantities(end+1, 1) = quantity;
        locations(end+1, 1) = location;
    end
end

function combined = localMergeDomainAudits(first, second)
    combined = first;
    combined.valid = first.valid && second.valid;
    combined.speedValid = first.speedValid && second.speedValid;
    combined.directionEndpointsValid = ...
        first.directionEndpointsValid ...
        && second.directionEndpointsValid;
    combined.yawMeasurementAvailable = ...
        first.yawMeasurementAvailable && second.yawMeasurementAvailable;
    combined.courseDirectionValid = ...
        first.courseDirectionValid && second.courseDirectionValid;
    combined.courseKinematicInversionValid = ...
        first.courseKinematicInversionValid ...
        && second.courseKinematicInversionValid;
    combined.courseModelBoundsConsistent = ...
        first.courseModelBoundsConsistent ...
        && second.courseModelBoundsConsistent;
    combined.minimumCourseTrueSpeedLowerBound = min( ...
        first.minimumCourseTrueSpeedLowerBound, ...
        second.minimumCourseTrueSpeedLowerBound);
    combined.maximumCourseSideslipError = max( ...
        first.maximumCourseSideslipError, ...
        second.maximumCourseSideslipError);
    combined.minimumCourseDirectionMagnitude = min( ...
        first.minimumCourseDirectionMagnitude, ...
        second.minimumCourseDirectionMagnitude);
    combined.maximumMeasuredYawRate = max( ...
        first.maximumMeasuredYawRate, second.maximumMeasuredYawRate);
    combined.minimumTargetSpeed = min( ...
        first.minimumTargetSpeed, second.minimumTargetSpeed);
    combined.maximumTargetScalarAcceleration = max( ...
        first.maximumTargetScalarAcceleration, ...
        second.maximumTargetScalarAcceleration);
    combined.maximumTargetYawRate = max( ...
        first.maximumTargetYawRate, second.maximumTargetYawRate);
    combined.maximumRelativePosition = max( ...
        first.maximumRelativePosition, ...
        second.maximumRelativePosition);
    combined.targetSaturationObserved = ...
        first.targetSaturationObserved ...
        || second.targetSaturationObserved;
    combined.minimumEgoSpeed = min( ...
        first.minimumEgoSpeed, second.minimumEgoSpeed);
    combined.maximumEgoSpeed = max( ...
        first.maximumEgoSpeed, second.maximumEgoSpeed);
    combined.evaluationPointCount = ...
        first.evaluationPointCount+second.evaluationPointCount;
    combined.violationQuantities = [ ...
        first.violationQuantities; second.violationQuantities];
    combined.violationLocations = [ ...
        first.violationLocations; second.violationLocations];
    combined.directionViolationQuantities = [ ...
        first.directionViolationQuantities; ...
        second.directionViolationQuantities];
    combined.directionViolationLocations = [ ...
        first.directionViolationLocations; ...
        second.directionViolationLocations];
    combined.estimatedStateChecked = ...
        first.estimatedStateChecked && second.estimatedStateChecked;
    combined.trueTrajectoryChecked = ...
        first.trueTrajectoryChecked && second.trueTrajectoryChecked;
end

function output = localOutput(runtime, observerInput)
    design = runtime.observerDesign;
    rotation = localRotation(runtime.yawEstimate);
    inertialVelocity = rotation*runtime.bodyVelocityEstimate;
    measuredBodyAcceleration = observerInput.bodyAcceleration;
    inertialAcceleration = rotation*measuredBodyAcceleration;
    courseGeometry = observerInput.courseGeometry;
    yawMeasurement = courseGeometry.correspondence;
    courseHeading = yawMeasurement.heading;
    egoState = [ ...
        runtime.positionEstimate(1); inertialVelocity(1); ...
        inertialAcceleration(1); runtime.positionEstimate(2); ...
        inertialVelocity(2); inertialAcceleration(2)];

    output = struct( ...
        "inertialVelocityEstimate",observerInput.gnssVelocity, ...
        "inertialVelocityEstimateTime",observerInput.time, ...
        "inertialVelocityEstimateErrorBound",observerInput.velocityErrorMaximum, ...
        "velocitySource",observerInput.velocitySource, ...
        "time", runtime.currentTime, ...
        "stateTime", runtime.currentTime, ...
        "inputSampleTime", observerInput.time, ...
        "lastGnssTime", runtime.lastGnssTime, ...
        "lastImuTime", runtime.lastImuTime, ...
        "lastGyroscopeTime", runtime.lastGyroscopeTime, ...
        "lastRadarTime", runtime.lastRadarTime, ...
        "egoState", egoState, ...
        "egoPositionInertial", runtime.positionEstimate, ...
        "egoVelocityInertial", inertialVelocity, ...
        "egoBodyVelocity", runtime.bodyVelocityEstimate, ...
        "egoAccelerationBody", measuredBodyAcceleration, ...
        "egoAccelerationInertial", inertialAcceleration, ...
        "egoYaw", runtime.yawEstimate, ...
        "yawEstimator", "gyro-plus-continuous-position-motion-innovation", ...
        "yawObserverCorrectionAvailable", norm(yawMeasurement.rotationVector)>0, ...
        "yawObservationSetInformative",yawMeasurement.informative, ...
        "egoYawRate", observerInput.yawRate, ...
        "egoYawRateMeasured", observerInput.yawRate, ...
        "yawCoursePseudoHeading", courseHeading, ...
        "yawCourseEstimatedSideslip", ...
            courseGeometry.estimatedSideslip, ...
        "yawCourseSideslipErrorMaximum", ...
            courseGeometry.sideslipErrorMaximum, ...
        "yawCourseSideslipSineErrorMaximum", ...
            courseGeometry.sineErrorMaximum, ...
        "yawCourseSideslipSpeedErrorContribution", ...
            courseGeometry.speedErrorContribution, ...
        "yawCourseSideslipYawRateAndModelContribution", ...
            courseGeometry.yawRateAndModelContribution, ...
        "yawCourseTrueSideslipInterval", ...
            courseGeometry.trueSideslipInterval, ...
        "yawCourseMeasuredSpeed", courseGeometry.measuredSpeed, ...
        "yawCourseTrueSpeedLowerBound", ...
            courseGeometry.trueSpeedLowerBound, ...
        "yawCourseKinematicInversionValid", ...
            courseGeometry.inversionValid, ...
        "yawCourseModelBoundsConsistent", ...
            courseGeometry.boundsConsistent, ...
        "yawCourseCertifiedRadius", yawMeasurement.radius, ...
        "yawCourseChannelValid", yawMeasurement.informative, ...
        "orientationSet", runtime.positionErrorBound.orientationSet, ...
        "orientationCertificateAvailable", runtime.positionErrorBound.orientationSet.valid, ...
        "certificateScope",struct( ...
            "continuousVectorField",true,"sampledImplementationCertified",false, ...
            "positionVelocityInterconnectionCertified",false, ...
            "yawAssessment","orientation set enclosed about the parallel yaw observer"), ...
        "radarDetectionAvailable", ...
            observerInput.radarDetectionAvailable, ...
        "targetCertifiedSpeedDomainValid", ...
            runtime.targetCertifiedSpeedDomainValid, ...
        "targetCertifiedSpeedDomainValidThisInterval", ...
            runtime.lastIntervalTargetCertifiedSpeedDomainValid, ...
        "minimumReconstructedTargetSpeed", ...
            runtime.minimumReconstructedTargetSpeed, ...
        "estimatedOperatingDomainValid", ...
            runtime.estimatedDomainAudit.valid, ...
        "estimatedOperatingDomainValidThisInterval", ...
            runtime.lastIntervalDomainAudit.valid, ...
        "estimatedOperatingDomainAudit", ...
            runtime.estimatedDomainAudit, ...
        "lastIntervalOperatingDomainAudit", ...
            runtime.lastIntervalDomainAudit, ...
        "targetState", runtime.targetState, ...
        "targetEstimate", localTargetEstimate(runtime, observerInput));
    output.relativePositionErrorBound = runtime.positionErrorBound.targetComponents(1);
    if ~runtime.positionErrorBound.valid
        output.relativePositionErrorBound = Inf;
    end
    output.positionErrorBoundAvailable = runtime.positionErrorBound.valid ...
        && isfinite(output.relativePositionErrorBound);
    output.egoYawErrorBound = runtime.positionErrorBound.yaw;
    output.egoBodyVelocityErrorBound = runtime.positionErrorBound.bodyVelocity;
    output.egoInertialVelocitySet = struct( ...
        "orientation",runtime.positionErrorBound.orientationSet, ...
        "bodyCenter",runtime.bodyVelocityEstimate, ...
        "bodyRadius",runtime.positionErrorBound.bodyVelocity, ...
        "trueNormMaximum",design.operatingDomain.egoSpeedMaximum, ...
        "definition","union over yaw of rotated body-frame ball intersected with true norm domain", ...
        "available",runtime.positionErrorBound.egoValid ...
            && runtime.positionErrorBound.orientationSet.valid);
    output.egoInertialVelocityErrorBound = runtime.positionErrorBound.bodyVelocity ...
        +2*min(norm(runtime.bodyVelocityEstimate),design.operatingDomain.egoSpeedMaximum) ...
        *sin(min(runtime.positionErrorBound.yaw,pi)/2);
    if ~output.egoInertialVelocitySet.available
        output.egoInertialVelocityErrorBound = Inf;
    end
    output = nrmmControllerErrorBounds("publish",output, runtime.positionErrorBound, ...
        observerInput, design);
    if output.controllerErrorBound.available && abs(runtime.currentTime-observerInput.time)<1e-9
        output.controllerErrorBound.jointPrediction=nrmmJointPrediction('contract',runtime,observerInput);
    end
end

function estimate = localTargetEstimate(runtime, observerInput)
    design = runtime.observerDesign;
    rotation = localRotation(runtime.yawEstimate);
    planarCross = [0.0, -1.0; 1.0, 0.0];
    ego = struct( ...
        "bodyVelocity", runtime.bodyVelocityEstimate, ...
        "yawRate", observerInput.yawRate);
    measuredBodyAcceleration = observerInput.bodyAcceleration;
    [~, estimate] = nrmmObserverVectorField("targetDerivative",  ...
        runtime.targetState, ego, ...
        design.target.domain);
    estimate.certifiedSpeedMinimum = ...
        design.target.domain.speedMinimum;
    estimate.certifiedSpeedDomainValid = ...
        estimate.targetSpeed >= estimate.certifiedSpeedMinimum;
    estimate.relativePositionDerivative = ...
        estimate.targetVelocity-runtime.bodyVelocityEstimate ...
        - observerInput.yawRate*planarCross ...
            * estimate.relativePosition;
    estimate.velocityDifferenceEgoFrame = ...
        estimate.targetVelocity-runtime.bodyVelocityEstimate;
    estimate.accelerationDifferenceEgoFrame = ...
        estimate.targetAcceleration-measuredBodyAcceleration;
    estimate.targetPositionInertial = runtime.positionEstimate ...
        + rotation*estimate.relativePosition;
    estimate.targetVelocityInertial = ...
        rotation*estimate.targetVelocity;
    estimate.targetAccelerationInertial = ...
        rotation*estimate.targetAcceleration;
    estimate.targetCourseAngleInertial = localWrapToPi( ...
        runtime.yawEstimate+estimate.targetCourseAngleEgoFrame);
    estimate.targetHeadingInertial = localWrapToPi( ...
        estimate.targetCourseAngleInertial ...
        - estimate.targetSideslip);
    estimate.stateTime = runtime.currentTime;
    estimate.estimateTime = runtime.currentTime;
    estimate.lastRadarTime = runtime.lastRadarTime;
    radius = runtime.positionErrorBound.targetComponents(1);
    available = runtime.positionErrorBound.valid && isfinite(radius);
    if ~available
        radius = Inf;
    end
    estimate.relativePositionErrorBound = radius;
    estimate.inertialRelativePositionErrorBound = radius ...
        +2*min(norm(estimate.relativePosition),runtime.positionErrorBound.trueRangeMaximum) ...
        *sin(min(runtime.positionErrorBound.yaw,pi)/2);
    estimate.inertialOutputSet = struct("orientation",runtime.positionErrorBound.orientationSet, ...
        "bodyCenters",runtime.targetState, ...
        "bodyRadii",runtime.positionErrorBound.targetComponents, ...
        "trueNormBounds",[runtime.positionErrorBound.trueRangeMaximum; ...
            design.target.domain.speedMaximum;design.target.domain.accelerationNormBound], ...
        "definition","union over yaw of rotated body-frame balls intersected with true norm domains", ...
        "available",available && runtime.positionErrorBound.orientationSet.valid);
    if ~runtime.positionErrorBound.orientationSet.valid
        estimate.inertialRelativePositionErrorBound = Inf;
    end
    estimate.positionErrorBound = struct("time",runtime.currentTime, ...
        "radius",radius,"frame","ego-body-at-state-time", ...
        "available",available,"reason",runtime.positionErrorBound.reason, ...
        "integrationErrorIncluded",true,"floatingPointVerified",false, ...
        "scope",runtime.positionErrorBound.scope, ...
        "futurePredictionIncluded",false);
    if strlength(runtime.targetIdentifier)>0
        estimate.trackId=runtime.targetIdentifier;
    end
end

function runtime = localRecordMeasurementTimes(runtime, observerInput)
    runtime.lastInputSampleTime = observerInput.time;
    runtime.lastGnssTime = observerInput.time;
    runtime.lastImuTime = observerInput.time;
    runtime.lastGyroscopeTime = observerInput.time;
    if observerInput.radarDetectionAvailable,runtime.lastRadarTime=observerInput.time;end
end

function observerInput = localSynchronizedInput(frame, runtime, knownInitialEgo)
    [radarRelativePosition, radarDetectionAvailable] = ...
        localRadarPosition(frame, runtime);
    observerInput = struct( ...
        "time", localRequiredFrameScalar(frame, "time"), ...
        "gnssPosition", [ ...
            localRequiredFrameScalar(frame, "xGps"); ...
            localRequiredFrameScalar(frame, "yGps")], ...
        "bodyAcceleration", [ ...
            localRequiredFrameScalar(frame, "longitudinalAcceleration"); ...
            localRequiredFrameScalar(frame, "lateralAcceleration")], ...
        "yawRate", localRequiredFrameScalar(frame, "yawRateMeasured"), ...
        "radarRelativePosition", radarRelativePosition, ...
        "radarDetectionAvailable", radarDetectionAvailable, ...
        "radarTargetIdentifier", runtime.targetIdentifier);
    tolerance = localTimeTolerance([observerInput.time; ...
        runtime.currentTime; runtime.samplePeriod]);
    if abs(observerInput.time-runtime.currentTime) > tolerance
        error("onlineNrmmTrackingRuntime:offSampleGrid", ...
            "The synchronized frame time must equal the observer time.");
    end

    % The controller's held input, when the frame carries it, makes the
    % shared-model lateral measurement available (nrmmEgoCourseGeometry).
    observerInput.heldInput = zeros(0,1);
    if isfield(frame,"heldSteeringAngle") && isfield(frame,"heldBrakingRatio")
        observerInput.heldInput = [double(frame.heldSteeringAngle);double(frame.heldBrakingRatio)];
    end
    % These measurements are held over the interval. Reuse their geometry
    % in every RK4 stage, domain audit, and output reconstruction.
    design = runtime.observerDesign;
    positionNoise=design.sensors.positionNoiseMaximum;
    if nargin>=3 && ~isempty(knownInitialEgo)
        % A consistent reading intersects a singleton in that same point.
        observerInput.gnssPosition=knownInitialEgo(1:2);
        observerInput.yawRate=knownInitialEgo(6);
        observerInput.exactInitialEgo=true;
        positionNoise=0;
    end
    posterior=nrmmObserverVectorField("positionVelocity", "measure",runtime.positionVelocity, ...
        observerInput.gnssPosition,positionNoise);
    observerInput.positionVelocity=posterior;
    observerInput.gnssVelocity=posterior.point(3:4); % Derived estimate, not a GNSS channel.
    observerInput.velocityErrorMaximum=posterior.velocityRadius;
    observerInput.velocitySource="position-observer-and-imu";
    observerInput.courseGeometry = nrmmEgoCourseGeometry("course",observerInput, design);
end

function [radar, available] = localRadarPosition(frame, runtime)
    if ~isstruct(frame) || ~isscalar(frame) || ~isfield(frame,"radarRelativePosition") ...
            || isempty(frame.radarRelativePosition)
        error("onlineNrmmTrackingRuntime:missingSynchronizedRadar", ...
            "Every observer frame must contain a synchronized radar position.");
    end
    radar=double(frame.radarRelativePosition);
    available=true;
    if isfield(frame,"radarDetectionAvailable") && ~isempty(frame.radarDetectionAvailable)
        available=frame.radarDetectionAvailable;
        if ~isscalar(available) || ~(islogical(available) || ...
                (isnumeric(available) && isfinite(available) && any(available==[0,1])))
            error("onlineNrmmTrackingRuntime:invalidRadarDetectionAvailability", ...
                "radarDetectionAvailable must be a logical scalar.");
        end
        available=logical(available);
    end
    if ~isvector(radar) || numel(radar)~=2
        error("onlineNrmmTrackingRuntime:invalidSynchronizedRadar", ...
            "radarRelativePosition must be a two-vector.");
    end
    radar=radar(:);
    if (available && any(~isfinite(radar))) || (~available && any(~isnan(radar)))
        error("onlineNrmmTrackingRuntime:invalidSynchronizedRadar", ...
            "A detected position must be finite; an unavailable position must be NaN.");
    end
    if isfield(frame,"radarTargetIdentifier") && ~isempty(frame.radarTargetIdentifier)
        identifier=string(frame.radarTargetIdentifier);
        if ~isscalar(identifier) || ismissing(identifier) || strlength(identifier)==0
            error("onlineNrmmTrackingRuntime:invalidRadarTargetIdentifier", ...
                "radarTargetIdentifier must be nonempty scalar text.");
        end
        if identifier~=runtime.targetIdentifier
            error("onlineNrmmTrackingRuntime:unknownRadarTargetIdentifier", ...
                "The measurement identifier must match the initialized target.");
        end
    end
end

function state = localPackState(runtime)
    state = [ ...
        runtime.bodyVelocityEstimate; ...
        runtime.positionEstimate; runtime.gnssPositionPredictor; ...
        runtime.targetState(:); runtime.targetOutputPredictor(:); runtime.yawEstimate];
end

function [bodyVelocity, position, gnssPositionPredictor, targetState, ...
        targetOutputPredictor, yaw] = localUnpackState(state)
    bodyVelocity = state(1:2);
    position = state(3:4);
    gnssPositionPredictor = state(5:6);
    targetState = state(7:12);
    targetOutputPredictor = state(13:14);
    yaw = state(end);
end

function state = localBoundState(packed)
    [velocity,~,~,target,predictor,yaw] = localUnpackState(packed);
    state = struct("yaw",yaw,"bodyVelocity",velocity, ...
        "targetState",target,"radarPredictor",predictor);
end

function targetState = localInitialTarget(options)
    targetState=localRequiredOptionVector(options,"targetInitialState",6);
end

function identifier = localTargetIdentifier(options)
    identifier="";
    if ~isfield(options,"targetIdentifier") || isempty(options.targetIdentifier),return;end
    identifier=string(options.targetIdentifier);
    if ~isscalar(identifier) || ismissing(identifier) || strlength(identifier)==0
        error("onlineNrmmTrackingRuntime:invalidTargetIdentifier", ...
            "options.targetIdentifier must be nonempty scalar text.");
    end
end

function value = localOptionFiniteScalar(options, fieldName, defaultValue)
    if isfield(options, fieldName) && ~isempty(options.(fieldName))
        value = double(options.(fieldName));
    else
        value = defaultValue;
    end
    if ~isscalar(value) || ~isfinite(value)
        error("onlineNrmmTrackingRuntime:invalidOption", ...
            "options.%s must be a finite scalar.", fieldName);
    end
end

function value = localRequiredOptionScalar(options, fieldName)
    if ~isfield(options, fieldName) || isempty(options.(fieldName))
        error("onlineNrmmTrackingRuntime:missingInitialState", ...
            "options.%s is required.", fieldName);
    end
    value = double(options.(fieldName));
    if ~isscalar(value) || ~isfinite(value)
        error("onlineNrmmTrackingRuntime:invalidInitialState", ...
            "options.%s must be a finite scalar.", fieldName);
    end
end

function value = localRequiredOptionVector(options, fieldName, count)
    if ~isfield(options, fieldName) || isempty(options.(fieldName))
        error("onlineNrmmTrackingRuntime:missingInitialState", ...
            "options.%s is required.", fieldName);
    end
    value = localOptionVector(options, fieldName, count, []);
end

function value = localOptionVector(options, fieldName, count, defaultValue)
    if isfield(options, fieldName) && ~isempty(options.(fieldName))
        value = double(options.(fieldName));
    else
        value = defaultValue;
    end
    if ~isequal(size(value), [count, 1]) || any(~isfinite(value))
        error("onlineNrmmTrackingRuntime:invalidInitialState", ...
            "options.%s must be a finite %d-by-1 vector.", ...
            fieldName, count);
    end
end

function value = localRequiredFrameScalar(frame, fieldName)
    if ~isstruct(frame) || ~isscalar(frame) ...
            || ~isfield(frame, fieldName) || isempty(frame.(fieldName))
        error("onlineNrmmTrackingRuntime:missingSynchronizedSignal", ...
            "Every observer frame must contain %s.", fieldName);
    end
    value = double(frame.(fieldName));
    if ~isscalar(value) || ~isfinite(value)
        error("onlineNrmmTrackingRuntime:invalidSynchronizedSignal", ...
            "frame.%s must be a finite scalar.", fieldName);
    end
end

function rotation = localRotation(yaw)
    rotation = [cos(yaw), -sin(yaw); sin(yaw), cos(yaw)];
end

function value = localWrapToPi(value)
    value = mod(value+pi, 2.0*pi)-pi;
end

function tolerance = localTimeTolerance(time)
    tolerance = 64.0*eps(max(1.0, max(abs(time))));
end

function localAddProjectPaths()
    % Avoid changing MATLAB's search path on every observer publication.
    % Detect an external path reset instead of caching availability forever.
    persistent preparedPath
    currentPath=path;
    if isequal(currentPath,preparedPath),return;end
    estimatorRoot=fileparts(mfilename("fullpath"));repoRoot=fileparts(estimatorRoot);
    required={char(fullfile(repoRoot,'config')),char(estimatorRoot)};
    nativePath=char(fullfile(repoRoot,'solver','nrmm'));
    if isfolder(nativePath),required{end+1}=nativePath;end
    entries=strsplit(currentPath,pathsep);missing=required(~ismember(required,entries));
    if ~isempty(missing),addpath(missing{:});end
    preparedPath=path;
end
