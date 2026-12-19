function varargout = onlineNrmmTrackingRuntime(action, varargin)
% GNSS/IMU and radar tracking. Prepare cfg offline with nrmmContinuousDesign.
% The continuous path integrates on each completed IMU interval. Supply
% frame.fixes = [GNSS positions; radar positions] (4xN) and matching
% endpoint fields. Use current heading cues at each readout. Tables
% prepared with nrmmInvariantDesign select the sampled comparator below.
% The invariant ellipsoid observer uses
% ellipsoidInitialize(time,X,rX,Z,rZ,cfg), [state,out]=ellipsoidStep(state,frame)
% and ellipsoidOutput(state). ellipsoidBudget(table,phase,tau,bounds)
% returns the prior scale and active ratios using the radar or GNSS
% table. Supply whole-hold bounds in table.channelBounds order.
% Complex x+iy denotes a plane in SI units.
% X = [relative position; inertial velocity difference; target acceleration]
% in current ego axes. Z = [ego position; inertial velocity; heading phasor]
% in world axes. Initial radii cover the three component errors separately.
% In the sampled comparator state.pe is the 2x2 translation shape and
% state.phase indexes the next gains. The continuous observer retains
% zE, u and cPsi with the scalar budgets sPsi and tau. headingRadius is a chord.
% The motion box and upcoming schedule use only this readout. The fields
% schedule, freeCenter and windowBudget describe the completed window.
% frame.time is the endpoint of the completed interval. position and
% relativePosition are current GNSS and radar columns (2x1). acceleration
% (2xN) and yawRate (1xN) describe consecutive measured IMU holds of
% durations (1xN). Bounds must cover hold errors and any residual biases.
% Shapes describe deterministic bounds in exact arithmetic. This floating
% point implementation does not perform validated interval arithmetic.
% Blocks without an ellipsoid prior use the conditional high-gain chains.
% egoSample processes a completed physical hold. targetPoint consumes
% radar positions in the transported gauge. initialize/step/sample/output
% expose the synchronized high-gain observer.

    action = lower(string(action));
    if ~isscalar(action)
        error("onlineNrmmTrackingRuntime:invalidAction", ...
            "Expected a supported scalar tracking action. See help onlineNrmmTrackingRuntime.");
    end
    switch action
        case "ellipsoidinitialize"
            varargout{1} = localEllipsoidInitialize(varargin{:});
        case "ellipsoidstep"
            [varargout{1},varargout{2}] = localEllipsoidStep(varargin{:});
        case "ellipsoidbudget"
            [varargout{1},varargout{2}] = localBudget(varargin{:});
        case "ellipsoidoutput"
            varargout{1} = localEllipsoidOutput(varargin{:});
        case "egoblock"
            [varargout{1},varargout{2}]=localEgoBlock(varargin{:});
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
            frame=nrmmSensorFrame.synchronizedInput(varargin{2},varargin{1});
            current=localHighGainMeasure(varargin{1},frame);
            varargout{1}=localHighGainOutput(current,frame);
        case "measurement"
            % Read the same bounded sensor geometry without advancing any
            % observer state. Track acquisition can retain this information
            % before the target-state observer has been initialized.
            varargout{1} = nrmmSensorFrame.synchronizedInput(varargin{2},varargin{1});
        case "resettarget"
            varargout{1} = localResetTarget(varargin{:});
        otherwise
            error("onlineNrmmTrackingRuntime:invalidAction", ...
                "Expected a supported scalar tracking action. See help onlineNrmmTrackingRuntime.");
    end
end

function [runtime,block]=localEgoBlock(runtime,samples,input,bias)
    block=[];
    if isempty(runtime) || ~isfield(runtime,'ego'),return;end
    count=numel(samples);
    states=zeros(6,count);errors=zeros(6,count);increments=zeros(2,count);limits=zeros(3,count);
    member=struct('sensorBias',bias);
    for j=1:count
        [runtime,out]=localEgoSample(runtime,samples(j),input,member,runtime.controllerConfig,[],true,j==count);
        states(:,j)=[out.egoPositionInertial;out.egoYaw;out.egoBodyVelocity;out.egoYawRate];
        errors(:,j)=out.controllerStateErrorBound;increments(:,j)=out.heldYawIncrement;
        hold=out.measuredHoldBounds;
        limits(:,j)=[hold.acceleration;hold.bodyAccelerationRate;hold.yawAcceleration];
    end
    block=struct('states',states,'errors',errors,'increments',increments,'limits',limits, ...
        'generator',out.controllerErrorBound.generator);
end

function [runtime,out]=localEgoSample(runtime,y,input,member,cfg,known,~,publish)
    if nargin<6,known=[];end
    if nargin<8,publish=true;end
    bias=member.sensorBias;position=y.position-bias(1:2);
    a=y.acceleration-bias(3:4);rate=y.yawRate-bias(5);
    first=isempty(runtime);noise=cfg.outputFeedback.noiseBounds;
    assert(first || isempty(known),'onlineNrmmTrackingRuntime:initialEgoReset','Exact prior applies only at initialization.');
    if first
        settings=estimatorConfigurationFromController(estimatorControllerIntegrationConfig(),cfg);
        c=settings.observer;
        c.measurement.gps.positionNoiseMaximum=noise(1);
        c.measurement.imu.noiseMaximum=noise(2);
        c.measurement.gyroscope.noiseMaximum=noise(3);
        d=c.ego.domain;x=member.ego;p=position;pr=noise(1);yr=pi;
        wr=d.speedMaximum+norm(x(4:5));
        if ~isempty(known),x=known;p=x(1:2);pr=0;yr=0;wr=0;rate=x(6);end
        runtime.ego=covariantHighGain.initializeEgo(p,x(3),x(4:5),pr,yr,wr,c);
        runtime.ego.previousFix=position;
        runtime.cfg=c;runtime.controllerConfig=cfg;
        runtime.rollingLimits=struct('acceleration',d.accelerationNormMaximum,'bodyAccelerationRate', ...
            d.bodyAccelerationRateMaximum,'yawAcceleration',d.yawAccelerationMaximum);
        runtime.rollingSettings=nrmmRollingBounds.settings(cfg);
        runtime.rollingCalibration=nrmmRollingBounds.calibration(cfg);
        runtime.observerDesign.egoModel=c.ego.model;
        if ~isempty(known) && all(known(5:6)==0),runtime.straightHeading=known(3);end
    end
    if input(1)~=0 && isfield(runtime,'straightHeading'),runtime=rmfield(runtime,'straightHeading');end
    c=runtime.cfg;vmax=c.ego.domain.speedMaximum;
    spread=c.ego.model.parameterUncertainty;
    increment=[];limits=runtime.rollingLimits;
    if ~first
        h=y.time-runtime.currentTime;
        assert(h>0,'onlineNrmmTrackingRuntime:nonmonotonicTime','Ego samples must advance in time.');
        prior=runtime.rollingMomentum;
        [limits,cone,rolling]=nrmmRollingBounds.hold(prior.body,h,limits,runtime.rollingCalibration, ...
            runtime.rollingSettings,vmax,c.ego.yaw.sideslipDomainMaximum);
        intervalKernel=@nrmmRollingBounds.interval;
        if coder.target('MATLAB') && exist('nrmmRollingIntervalMex','file')==3
            intervalKernel=@nrmmRollingIntervalMex;
        end
        [increment,limits]=nrmmRollingBounds.increment(prior.body,h,runtime.rate,rate,noise(3),input, ...
            limits,runtime.rollingLimits,runtime.rollingCalibration,cfg.vehicle.wheelbase,spread,vmax,rolling,intervalKernel);
        % This body box is at the START of the hold. Transport it through
        % the measured turn and acceleration together with the ego chain.
        bodyBox=prior.body(1:2,:);
        proxy=mean(bodyBox,2);
        proxyRadius=norm(diff(bodyBox,1,2))/2;
        runtime.ego=covariantHighGain.advanceEgo(runtime.ego,position,a,h,increment(1),increment(2),limits,c,proxy,proxyRadius);
    end
    s=runtime.ego;
    v=s.v;
    vr=s.velocityRadius;
    rateRadius=noise(3);
    if ~isempty(known),rateRadius=0;end
    bounds=[s.positionRadius;s.positionRadius;s.angleRadius;vr;vr;rateRadius];
    if isfield(runtime,'straightHeading')
        assert(abs(rate)<=noise(3)+1e-9 && abs(a(2))<=noise(2)+1e-9, ...
            'onlineNrmmTrackingRuntime:inconsistentStraightMotion','Gyro or IMU contradicts the straight prior.');
        s.yaw=runtime.straightHeading;s.angleRadius=0;s.gyroYaw=s.yaw;s.gyroRadius=0;
        v=s.v;v(2)=0;
        s.v=v;s.w=covariantHighGain.rotate(s.yaw,v);rate=0;
        % Projection on the known line can only reduce the velocity error.
        bounds([3,5,6])=0;bounds(4)=s.velocityRadius;
    end
    runtime.ego=s;runtime.currentTime=y.time;runtime.rate=rate;
    box=[v;rate]+bounds(4:6)*[-1,1];
    box(1:2,1)=max(box(1:2,1),s.reachableVelocity-s.reachableRadius);
    box(1:2,2)=min(box(1:2,2),s.reachableVelocity+s.reachableRadius);
    if first,prior=struct('time',y.time,'body',box,'tangent',0,'momentum',box(1,:));end
    if ~first && ~isfield(runtime,'straightHeading')
        sensors=struct('velocityNoiseMaximum',s.velocityRadius,'gyroscopeNoiseMaximum',noise(3), ...
            'accelerometerNoiseMaximum',noise(2));
        if coder.target('MATLAB') && exist('nrmmLateralIntervalMex','file')==3
            values=nrmmLateralIntervalMex(s.w,rate,a,input,c.ego.model,sensors,cone);
            lower=values(2);upper=values(3);consistent=logical(values(5));
        else
            lateral=nrmmEgoCourseGeometry("lateralVelocity",s.w,rate,a,input,c.ego.model,sensors,cone);
            lower=lateral.lower;upper=lateral.upper;consistent=lateral.consistent;
        end
        if consistent
            box(2,:)=[max(box(2,1),lower),min(box(2,2),upper)];
        end
    end
    if coder.target('MATLAB') && exist('nrmmRollingMomentumMex','file')==3
        runtime.rollingMomentum=nrmmRollingMomentumMex(prior,~first,y.time,box,true,input,a,runtime.rollingCalibration,limits,spread);
    else
        runtime.rollingMomentum=nrmmRollingBounds.momentum(prior,~first,y.time,box,true,input,a,runtime.rollingCalibration,limits,spread);
    end
    % Box projection is nonexpansive for every force-consistent velocity.
    % Intersect the old radius with the farthest corner distance.
    body=runtime.rollingMomentum.body;
    v=min(body(1:2,2),max(body(1:2,1),v));
    s.v=v;s.w=covariantHighGain.rotate(s.yaw,v);
    physicalRadius=norm(max(abs(body(1:2,:)-v),[],2));
    s.velocityRadius=min(s.velocityRadius,physicalRadius);
    runtime.ego=s;
    bounds(4:5)=min(s.velocityRadius,max(abs(body(1:2,:)-v),[],2));
    vr=min(s.velocityRadius,norm(bounds(4:5)));
    out=struct('egoPositionInertial',s.p,'egoYaw',s.yaw,'egoBodyVelocity',v,'egoYawRate',rate, ...
        'inertialVelocityEstimateErrorBound',s.velocityRadius+2*norm(v)*sin(s.angleRadius/2),'stateTime',y.time,'controllerStateErrorBound',bounds,'egoBodyVelocityErrorBound',vr, ...
        'controllerErrorBound',struct('available',true,'bounds',bounds), ...
        'heldYawIncrement',increment,'measuredHoldBounds',limits);
    if publish,out.controllerErrorBound.generator=diag(bounds);end
    out=localPublishBodyInterval(out,runtime.rollingMomentum.body,[v;rate]);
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

function [design,kernel,settings,bound,integrator]=localPointDesign(cfg,~)
    persistent cacheKey cachedDesign cachedSettings
    key={cfg.target,cfg.collision.encounterRangeMeters,cfg.outputFeedback.sensorPeriod};
    kernel=[];bound=[];integrator=[];
    if isequaln(cacheKey,key)
        design=cachedDesign;settings=cachedSettings;return
    end
    nrmmSensorFrame.addProjectPaths();
    settings=estimatorControllerIntegrationConfig();
    settings.observer.runtime.samplePeriod=cfg.outputFeedback.sensorPeriod;
    if ~isempty(cfg.target.observerDomain)
        for name=string(fieldnames(cfg.target.observerDomain)).'
            settings.observer.target.domain.(name)=cfg.target.observerDomain.(name);
        end
    end
    settings.observer.target.domain.rearAxleDistance=cfg.target.rearAxleDistance;
    settings.observer.target.domain.relativePositionMaximum=cfg.collision.encounterRangeMeters;
    joint=covariantHighGain.parameters(settings.observer);
    design=joint.target;
    domain=design.domain;
    dt=settings.observer.runtime.samplePeriod;
    horizon=settings.sensor.radar.maximumTrackCoastDuration;
    if domain.scalarAccelerationMaximum>0,horizon=domain.speedMaximum/domain.scalarAccelerationMaximum;end
    levels=max(0,ceil(log2(horizon/dt)));
    tau=dt*unique([0,1,2,3,2.^(0:levels)]);
    settings.motionStripTimes=tau;
    cacheKey=key;cachedDesign=design;cachedSettings=settings;
end

function [track,motion]=localTargetPoint(track,time,position,egoHeading,cfg,relativeHeading,positionErrorRadius)
    if nargin<6 || isempty(relativeHeading),relativeHeading=NaN;end
    if nargin<7 || isempty(positionErrorRadius),positionErrorRadius=cfg.outputFeedback.noiseBounds(4);end
    [design,kernel,settings,bound,integrator]=localPointDesign(cfg);
    [track,motion]=localTargetSample(track,time,position,egoHeading,cfg,relativeHeading, ...
        positionErrorRadius,design,kernel,settings,bound,integrator);
end

function [track,motion]=localTargetSample(track,time,reading,egoHeading,~,relativeHeading,radius, ...
        design,~,settings,~,~)
    domain=design.domain;
    seen=~isempty(reading);motion=[];
    position=zeros(2,1);
    if seen,position(:)=reading(:);end
    fix=position;
    if isempty(track) || ~isfield(track,'generators') || track.detections==0 || ...
            (seen && time-track.lastReturn>settings.sensor.radar.maximumTrackCoastDuration)
        assert(seen,'onlineNrmmTrackingRuntime:missingFirstReturn','Radar must initialize a track.');
        limits=[domain.scalarAccelerationMaximum,domain.sideslipMaximum];
        track=struct('state',[fix;zeros(4,1)],'time',time,'lastReturn',time, ...
            'errorBound',struct('targetComponents',[radius;domain.speedMaximum;domain.accelerationNormBound]), ...
            'initialized',false,'observableOrder',0,'heading',egoHeading,'detections',0,'restCompatible',false, ...
            'motionBounds',[-limits;limits],'positionBounds',fix+[-radius,radius], ...
            'speedUpper',domain.speedMaximum,'velocityBounds',repmat([-domain.speedMaximum,domain.speedMaximum],2,1),'positionDisk',[fix;radius], ...
            'acquiredAt',time,'lastReturnHeading',NaN,'center',[fix,zeros(2)], ...
            'generators',[diag([radius,domain.speedMaximum,domain.accelerationNormBound]),zeros(3,33)], ...
            'clock',[[0,-limits(1);domain.speedMaximum,-limits(1);domain.speedMaximum,limits(1);0,limits(1)].',zeros(2,4)], ...
            'clockSize',4,'targetChain',covariantHighGain.initializeTarget(fix,radius,design), ...
            'positionMoment',struct('point',fix,'radius',radius,'extent',zeros(2,1), ...
            'age',0,'remainder',0),'courseArc',[0;pi], ...
            'velocityDisk',[0;0;domain.speedMaximum],'movingAcceleration',[-limits(1);limits(1)], ...
            'expired',false,'motionStrips',localInitialStrips(fix,radius,domain,settings));

    end
    h=time-track.time;
    assert(h>=0,'onlineNrmmTrackingRuntime:nonmonotonicTime','Target samples must be time ordered.');
    assert(isfield(track,'targetChain') && isfield(track.targetChain,'P'), ...
        'onlineNrmmTrackingRuntime:incompatibleTrack','A continuing track needs its high-gain filter and error shape.');
    fixRadius=radius;
    if ~seen
        velocity=track.state(3:4);
        fix=track.targetChain.fix+h*velocity;
        velocityError=domain.speedMaximum+norm(velocity);
        fixRadius=track.targetChain.fixRadius+h*velocityError+h^2*domain.accelerationNormBound/2;
    end
    if seen && h>0 && track.targetChain.fresh
        % At the first completed chord initialize B2 and Q with the
        % bounded secant. This changes only the point prior. Enclose the
        % whole initialization shift without assuming the secant is exact.
        delta=fix-track.targetChain.fix;
        if norm(delta)>fixRadius+track.targetChain.fixRadius
            velocity=delta*min(1/h,domain.speedMaximum/norm(delta));
            shift=-velocity*((1:4)/design.bandwidth);
            track.targetChain.z=track.targetChain.z+shift;
            vector=complex(shift(1,:),shift(2,:)).';
            track.targetChain.P=2*(track.targetChain.P+vector*vector');
            track.targetChain.channelRadius=track.targetChain.channelRadius+abs(vector);
        end
    end
    track.targetChain=covariantHighGain.advanceTarget(track.targetChain,fix,fixRadius,h,design);
    % A column g represents one planar unit disk shared by p, v and a.
    % Only a bounded-dimensional enclosure of the present Cartesian jet is carried.
    if ~coder.target('MATLAB')
        coder.varsize('G',[3,45],[false,true]);
        coder.varsize('polygon',[2,Inf],[false,true]);
    end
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
    if ~isfield(track,'positionMoment')
        elapsed=0;
        track.positionMoment=struct('point',center(:,1),'radius',radii(1),'extent',zeros(2,1), ...
            'age',0,'remainder',0);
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
    curvatureBounds=sin(track.motionBounds(:,2))/domain.rearAxleDistance;
    maxCurvature=max(abs(curvatureBounds));
    turnPath=min(domain.yawRateMaximum,speedPath*maxCurvature);
    accelPath=min(domain.accelerationNormBound,hypot(drive,speedPath*turnPath));
    ageIncrement=moment.age*elapsed+elapsed^2/2;
    moment.remainder=moment.remainder+ageIncrement*accelPath;
    moment.age=moment.age+elapsed;
    velocity=center(:,2);velocityRadius=radii(2);
    if ~isfield(track,'courseArc'),track.courseArc=[0;pi];end
    track.courseArc(2)=min(pi,track.courseArc(2)+turnPath*h);
    arcStrip=[];clockNormal=[1,0];lower=0;upper=Inf;chordDirection=0;chordHalfWidth=pi;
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
        % Curvature is constant over the whole observed arc. Its speed
        % bound here must cover that arc, including any braking to rest.
        totalTurn=min(domain.yawRateMaximum,domain.speedMaximum*maxCurvature)*moment.age;
        if totalTurn<=pi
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
            [track.courseArc,travel]=covariantHighGain.chordBounds(track.courseArc, ...
                [course;halfWidth],[lower;upper],curvatureBounds,totalTurn);
            % Only the still-moving clock obeys s = age*V - age^2*A/2.
            if isfinite(travel(2))
                arcStrip=travel.'/moment.age;
                clockNormal=[1,-moment.age/2];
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
        covariance=delta*delta.';
        axisAngle=atan2(2*covariance(1,2),covariance(1,1)-covariance(2,2))/2;
        basis=nrmmSensorFrame.rotation(axisAngle);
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
        track.movingAcceleration=movingAcceleration;
    end
    track.expired=time-track.lastReturn>settings.sensor.radar.maximumTrackCoastDuration;
    if track.expired
        track.initialized=false;return
    end
    moving=norm(velocity)>velocityRadius;
    yawMeasured=seen && isfinite(relativeHeading);
    track.restCompatible=stopped;
    if ~stopped
        track.targetChain.latentSpeed(1)=max(track.targetChain.latentSpeed(1),lo);
    end
    track.targetChain.latentSpeed(2)=min(track.targetChain.latentSpeed(2),track.speedUpper);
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
    kappa=sin(track.motionBounds(:,2))/domain.rearAxleDistance;
    [track.state,fit,algebraic]=covariantHighGain.decode(track.targetChain,design, ...
        [lo,track.motionBounds(1,1),kappa(1);track.speedUpper,track.motionBounds(2,1),kappa(2)],stopped);
    track.targetChain.signedSpeed=fit(1);
    decodedPosition=track.state(1:2);
    for axis=1:2
        disk=decodedPosition(axis)+[-1;1]*algebraic.radii(1);
        track.positionBounds(axis,:)=jordanMomentConsistency.intersect(track.positionBounds(axis,:).',disk).';
    end
    track.state(1:2)=max(track.positionBounds(:,1),min(track.positionBounds(:,2),track.state(1:2)));
    % Recenter the independent physical enclosure about the actual decoder.
    track.errorBound.targetComponents=radii+vecnorm(center-reshape(track.state,2,3)).';
    track.errorBound.targetComponents(2)=min(track.errorBound.targetComponents(2), ...
        norm(velocity-track.state(3:4))+velocityRadius);
    algebraic.radii(1)=algebraic.radii(1)+norm(track.state(1:2)-decodedPosition);
    track.errorBound.targetComponents=min(track.errorBound.targetComponents,algebraic.radii);
    if algebraic.radii(2)<velocityRadius
        velocity=track.state(3:4);velocityRadius=algebraic.radii(2);
        track.velocityDisk=[velocity;velocityRadius];
        track.speedUpper=min(track.speedUpper,norm(velocity)+velocityRadius);
    end
    moving=norm(velocity)>velocityRadius;
    track.speedUpper=min(track.speedUpper,algebraic.intrinsicBounds(2,1));
    track.movingAcceleration=jordanMomentConsistency.intersect(track.movingAcceleration,algebraic.movingBounds(:,2));
    if ~stopped
        a=track.movingAcceleration;
        beta=asin(max(-1,min(1,domain.rearAxleDistance*algebraic.intrinsicBounds(:,3))));
        track.motionBounds(:,1)=a;
        track.motionBounds(:,2)=jordanMomentConsistency.intersect(track.motionBounds(:,2),beta);
    end
    if moving && lower>0 && chordHalfWidth<pi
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
    beta=asin(max(-1,min(1,domain.rearAxleDistance*fit(3))));
    if yawMeasured
        track.heading=atan2(sin(track.lastReturnHeading),cos(track.lastReturnHeading));
    elseif stopped && track.courseArc(2)<pi/2
        track.heading=track.courseArc(1)-mean(track.motionBounds(:,2));
    elseif ~stopped && fit(1)>0
        track.heading=atan2(track.state(4),track.state(3))-beta;
    elseif track.courseArc(2)<pi/2
        track.heading=track.courseArc(1)-mean(track.motionBounds(:,2));
    end
    motion=[track.heading;max(0,fit(1));fit(2);beta];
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
        track.motionStrips=localInitialStrips(mean(p,2),max(diff(p,1,2))/2,domain,settings);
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

function strips=localInitialStrips(position,radius,domain,settings)
    tau=settings.motionStripTimes;
    strips=struct('tau',tau,'center',repmat(position,1,numel(tau)), ...
        'width',ones(2,1)*(radius+domain.speedMaximum*tau));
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
    runtime.targetState=physicalState;
    runtime.targetChain=[];
    runtime.lastRadarTime=NaN;
end

function runtime = localInitialize(cfg, options, observerDesign)
    nrmmSensorFrame.addProjectPaths();
    if nargin < 1 || isempty(cfg)
        cfg = nrmmTrackingConfig();
    end
    if nargin < 2 || isempty(options)
        options = struct();
    end
    samplePeriod = cfg.runtime.samplePeriod;
    integrationStepMaximum = cfg.runtime.integrationStepMaximum;
    validateattributes(samplePeriod, {'double'}, ...
        {'real', 'scalar', 'finite', 'positive'}, mfilename, ...
        'cfg.runtime.samplePeriod');
    validateattributes(integrationStepMaximum, {'double'}, ...
        {'real', 'scalar', 'finite', 'positive'}, mfilename, ...
        'cfg.runtime.integrationStepMaximum');
    expected=covariantHighGain.parameters(cfg);
    if nargin<3 || isempty(observerDesign)
        observerDesign=expected;
    elseif ~isequaln(observerDesign,expected)
        error('onlineNrmmTrackingRuntime:incompatibleDesign', ...
            'Use the conditional high-gain design for the supplied sensor configuration.');
    end
    runtime=localHighGainInitialize(cfg,options,observerDesign);
end

function [runtime,output]=localStep(runtime,frame,publishCurrent)
    if nargin<3,publishCurrent=false;end
    u=nrmmSensorFrame.synchronizedInput(frame,runtime);
    [runtime,output]=localHighGainStep(runtime,u,publishCurrent);
end

function rt=localHighGainInitialize(cfg,o,design)
    p=nrmmSensorFrame.requiredOptionVector(o,"egoInitialPosition",2);
    v=nrmmSensorFrame.requiredOptionVector(o,"egoInitialBodyVelocity",2);
    yaw=nrmmSensorFrame.optionFiniteScalar(o,"egoInitialYaw",0);
    yawRadius=pi;wRadius=cfg.ego.domain.speedMaximum+norm(v);
    if isfield(o,'initialErrorBounds') && isfield(o.initialErrorBounds,'yaw')
        yawRadius=o.initialErrorBounds.yaw;
        wRadius=o.initialErrorBounds.bodyVelocity;
    end
    if isfield(o,'inertialVelocityInitialization')
        wRadius=o.inertialVelocityInitialization.radius;
        v=covariantHighGain.rotate(-yaw,o.inertialVelocityInitialization.value);
        wRadius=wRadius+2*norm(v)*sin(yawRadius/2);
    end
    ego=covariantHighGain.initializeEgo(p,yaw,v,cfg.measurement.gps.positionNoiseMaximum,yawRadius,wRadius,cfg);
    d=cfg.ego.domain;
    rt=struct('cfg',cfg,'observerDesign',design,'ego',ego,'targetChain',[], ...
        'targetState',nrmmSensorFrame.initialTarget(o),'targetIdentifier',nrmmSensorFrame.targetIdentifier(o), ...
        'samplePeriod',cfg.runtime.samplePeriod,'currentTime',nrmmSensorFrame.optionFiniteScalar(o,"initialTime",0), ...
        'lastRadarTime',NaN,'lastInputSampleTime',NaN,'lastGnssTime',NaN,'lastImuTime',NaN,'lastGyroscopeTime',NaN, ...
        'minimumReconstructedTargetSpeed',Inf,'maximumRange',0,'domainValid',true, ...
        'hold',struct('acceleration',d.accelerationNormMaximum,'bodyAccelerationRate',d.bodyAccelerationRateMaximum, ...
        'yawAcceleration',d.yawAccelerationMaximum));
end

function rt=localHighGainMeasure(rt,u)
    cfg=rt.cfg;
    if isnan(rt.lastInputSampleTime)
        % An arbitrary initial position guess has no error certificate.
        % Align its origin to the first bounded GNSS fix.
        rt.ego.p=u.gnssPosition;
        rt.ego.b(1)=complex(rt.ego.p(1),rt.ego.p(2));
    end
    if u.radarDetectionAvailable
        if isempty(rt.targetChain)
            fix=u.radarRelativePosition;
            rt.targetChain=struct('x',[complex(fix(1),fix(2));0;0;0], ...
                'fix',fix,'fixRadius',cfg.measurement.radar.noiseMaximum,'fresh',true);
        end
        rt.targetChain.fix=u.radarRelativePosition;rt.targetChain.fixRadius=cfg.measurement.radar.noiseMaximum;
    end
    rt=nrmmSensorFrame.recordMeasurementTimes(rt,u);
end

function [rt,out]=localHighGainStep(rt,u,current)
    rt=localHighGainMeasure(rt,u);
    if current,out=localHighGainOutput(rt,u);end
    c=rt.cfg;s=rt.ego;g=rt.observerDesign.highGain;
    h=rt.samplePeriod;
    % Only reset measured positions. Missing radar keeps its prediction.
    measured=~isempty(rt.targetChain);
    target=complex(zeros(4,1));radar=complex(0);
    if measured
        target=rt.targetChain.x;
        radar=complex(rt.targetChain.fix(1),rt.targetChain.fix(2));
    end
    position=complex(u.gnssPosition(1),u.gnssPosition(2));
    x=[s.b;s.m;s.yaw;target;position;radar];
    lateral=localLateralCue(s,u,c);
    accel=complex(u.bodyAcceleration(1),u.bodyAcceleration(2));
    count=ceil(h/c.runtime.integrationStepMaximum);
    x=covariantHighGain.integrate(x,accel,u.yawRate,lateral,g,measured,h,count);

    % Recenter independent physical disks about the numerical point.
    % No part of the point iteration is used to reject a physical branch.
    turn=h*u.yawRate;
    rateError=min(c.ego.domain.yawRateMaximum+abs(u.yawRate), ...
        c.measurement.gyroscope.noiseMaximum+h*rt.hold.yawAcceleration);
    chord=2*sin(min(pi,h*rateError)/2);
    v=s.v;vmax=c.ego.domain.speedMaximum;
    if measured
        dtTravel=h*min(vmax+norm(v),s.velocityRadius+rt.hold.acceleration*h/2);
        lever=rt.targetChain.fix-h*v;
        center=covariantHighGain.rotate(-turn,lever);
        fix=[real(x(11));imag(x(11))];
        rt.targetChain.fixRadius=rt.targetChain.fixRadius+dtTravel+chord*norm(lever) ...
            +h*c.target.domain.speedMaximum+norm(center-fix);
        rt.targetChain.fix=fix;rt.targetChain.x=x(6:9);rt.targetChain.fresh=false;
    end
    s.b=x(1:2);s.m=x(3:4);s.yaw=real(x(5));
    s.gyroYaw=s.gyroYaw+turn;s.gyroRadius=min(pi,s.gyroRadius+h*rateError);
    s.angleRadius=min(pi,s.gyroRadius+abs(angle(exp(1i*(s.yaw-s.gyroYaw)))));
    world=s.b+exp(1i*s.yaw)*s.m;
    s.p=[real(world(1));imag(world(1))];
    s.w=g.egoPole*[real(world(2));imag(world(2))];
    s.v=covariantHighGain.rotate(-s.yaw,s.w);
    s.positionRadius=norm(s.p-u.gnssPosition)+c.measurement.gps.positionNoiseMaximum+h*vmax;
    s.velocityRadius=min(vmax+norm(s.v),s.velocityRadius+chord*norm(v) ...
        +h*rt.hold.acceleration+norm(s.v-covariantHighGain.rotate(-turn,v)));
    rt.ego=s;
    rt.currentTime=u.time+h;
    [advanced,rt.targetState]=localHighGainOutput(rt,u);
    rt.minimumReconstructedTargetSpeed=advanced.minimumReconstructedTargetSpeed;
    rt.bodyVelocityEstimate=advanced.egoBodyVelocity;
    rt.maximumRange=advanced.estimatedOperatingDomainAudit.maximumRelativePosition;
    rt.domainValid=advanced.estimatedOperatingDomainValid;
    if ~current,out=advanced;end
end

function cue=localLateralCue(s,u,c)
    cue=NaN;
    if isfield(c.ego,'model')
        % The tire model supplies lateral velocity only. The body-speed
        % disk must also resolve the sign of the filtered forward vector.
        if isempty(u.heldInput) || s.v(1)-s.velocityRadius<=c.highGain.egoPole*real(s.m(2)),return;end
        sensor=struct('velocityNoiseMaximum',s.velocityRadius, ...
            'gyroscopeNoiseMaximum',c.measurement.gyroscope.noiseMaximum, ...
            'accelerometerNoiseMaximum',c.measurement.imu.noiseMaximum);
        lateral=nrmmEgoCourseGeometry("lateralVelocity",s.w,u.yawRate,u.bodyAcceleration, ...
            u.heldInput,c.ego.model,sensor,c.ego.yaw.sideslipDomainMaximum);
        if lateral.consistent && lateral.informative,cue=lateral.center;end
    elseif isfinite(c.ego.yaw.singleTrackYawRateMismatchMaximum)
        % Only the kinematic experiment supplies this forward-branch cue.
        cue=c.ego.yaw.rearAxleDistance*u.yawRate;
    end
end

function [out,x]=localHighGainOutput(rt,u)
    s=rt.ego;design=rt.observerDesign;d=design.target.domain;
    x=rt.targetState;
    valid=~isempty(rt.targetChain) && design.target.modelJerkMaximum==0;
    if ~isempty(rt.targetChain)
        k=sin(d.sideslipMaximum)/d.rearAxleDistance;
        if ~rt.targetChain.fresh
            [rho,q,accel,residual]=covariantHighGain.point(rt.targetChain.x,design.target.bandwidth, ...
                design.target.turnLimit,design.target.iterations);
            x=[real(rho);imag(rho);real(q);imag(q);real(accel);imag(accel)];
            speed=abs(q);along=0;curvature=0;
            if speed>0
                tangential=conj(q/speed)*accel;
                along=real(tangential);
                curvature=max(-k,min(k,imag(tangential)/speed^2));
            end
            fit=[speed,along,curvature];
            radii=[rt.targetChain.fixRadius+norm(rt.targetChain.fix-x(1:2)); ...
                speed+d.speedMaximum;abs(accel)+d.accelerationNormBound];
        else
            % Convert a supplied Cartesian initialization once at admission.
            speed=norm(x(3:4));along=0;curvature=0;
            if speed>0
                direction=x(3:4)/speed;along=direction.'*x(5:6);
                curvature=[-direction(2),direction(1)]*x(5:6)/speed^2;
            end
            fit=[speed,along,min(k,max(-k,curvature))];
            radii=[rt.targetChain.fixRadius+norm(rt.targetChain.fix-x(1:2)); ...
                norm(x(3:4))+d.speedMaximum;norm(x(5:6))+d.accelerationNormBound];
        end
    else
        fit=[0,0,0];radii=Inf(3,1);
    end
    R=nrmmSensorFrame.rotation(s.yaw);v=s.v;acc=R*u.bodyAcceleration;
    speed=norm(x(3:4));course=atan2(x(4),x(3));beta=asin(d.rearAxleDistance*fit(3));
    est=struct('relativePosition',x(1:2),'targetVelocity',x(3:4),'targetAcceleration',x(5:6), ...
        'targetPositionInertial',s.p+R*x(1:2),'targetVelocityInertial',R*x(3:4), ...
        'targetAccelerationInertial',R*x(5:6),'targetSpeed',speed,'targetYawRate',speed*fit(3), ...
        'targetCourseAngleEgoFrame',course,'targetScalarAcceleration',fit(2),'targetSideslip',beta, ...
        'targetHeadingInertial',nrmmSensorFrame.wrapToPi(s.yaw+course-beta),'targetRearAxleDistance',d.rearAxleDistance, ...
        'stateTime',rt.currentTime,'estimateTime',rt.currentTime,'lastRadarTime',rt.lastRadarTime, ...
        'relativePositionErrorBound',radii(1));
    est.relativeVelocity=x(3:4)-v-u.yawRate*[-x(2);x(1)];
    est.targetCourseAngleInertial=nrmmSensorFrame.wrapToPi(s.yaw+course);
    kmax=sin(d.sideslipMaximum)/d.rearAxleDistance;
    est.intrinsicBounds=[0,-d.scalarAccelerationMaximum,-kmax;d.speedMaximum,d.scalarAccelerationMaximum,kmax];
    est.intrinsicCourseRadius=pi;
    if ~isempty(rt.targetChain) && ~rt.targetChain.fresh
        est.algebraicCertificate=struct('radii',radii,'residual',abs(residual), ...
            'usedFullRegression',false,'usedMomentIdentity',false);
    end
    est.positionErrorBound=struct('time',rt.currentTime,'available',valid,'radius',radii(1), ...
        'frame',"ego-body-at-state-time",'integrationErrorIncluded',true,'floatingPointVerified',false);
    if strlength(rt.targetIdentifier)>0,est.trackId=rt.targetIdentifier;end
    speedOK=speed>=d.speedMinimum && speed<=d.speedMaximum;
    domainOK=speedOK && norm(x(1:2))<=d.relativePositionMaximum && norm(x(5:6))<=d.accelerationNormBound ...
        && abs(est.targetYawRate)<=d.yawRateMaximum;
    audit=struct('maximumRelativePosition',max(rt.maximumRange,norm(x(1:2))), ...
        'violationQuantities',strings(0,1),'valid',domainOK);
    if ~domainOK,audit.violationQuantities="decoded-state-domain";end
    orientation=nrmmYawSet("initialize",s.yaw,s.angleRadius);
    out=struct('time',rt.currentTime,'stateTime',rt.currentTime,'inputSampleTime',u.time, ...
        'egoState',reshape([s.p,s.w,acc].',6,1),'egoPositionInertial',s.p,'egoVelocityInertial',s.w, ...
        'egoYaw',s.yaw,'egoYawRate',u.yawRate,'egoBodyVelocity',v,'egoAccelerationBody',u.bodyAcceleration, ...
        'egoAccelerationInertial',acc,'targetEstimate',est,'targetState',x,'lastRadarTime',rt.lastRadarTime, ...
        'radarDetectionAvailable',u.radarDetectionAvailable,'relativePositionErrorBound',radii(1), ...
        'positionErrorBoundAvailable',valid,'egoInertialVelocityErrorBound',s.velocityRadius+2*norm(v)*sin(s.angleRadius/2), ...
        'minimumReconstructedTargetSpeed',min(rt.minimumReconstructedTargetSpeed,speed), ...
        'targetCertifiedSpeedDomainValidThisInterval',speedOK,'targetCertifiedSpeedDomainValid',rt.minimumReconstructedTargetSpeed>=d.speedMinimum && speedOK, ...
        'estimatedOperatingDomainValidThisInterval',domainOK,'estimatedOperatingDomainValid',rt.domainValid && domainOK, ...
        'estimatedOperatingDomainAudit',audit,'orientationSet',orientation,'targetChain',rt.targetChain, ...
        'orientationCertificateAvailable',true,'yawCourseChannelValid',false, ...
        'velocitySource',"conditional-high-gain",'yawEstimator',"conditional-heading-alignment", ...
        'lastGnssTime',rt.lastGnssTime,'lastImuTime',rt.lastImuTime,'lastGyroscopeTime',rt.lastGyroscopeTime, ...
        'certificateScope',struct('sampledImplementationCertified',false,'continuousVectorField',true));
    out.currentMeasurement=u;
    bound=struct('yaw',s.angleRadius,'bodyVelocity',s.velocityRadius, ...
        'holdBounds',rt.hold,'egoValid',true,'valid',valid,'orientationSet',orientation, ...
        'trueRangeMaximum',d.relativePositionMaximum,'targetComponents',radii,'scope',"conditional high-gain observer physical enclosure");
    % Include rest in the physical prediction even on a moving test chart.
    design.target.domain.speedMinimum=0;
    out=nrmmControllerErrorBounds("publish",out,bound,u,design);
end

function state = localEllipsoidInitialize(time,x,rx,z,rz,cfg)
    arguments
        time (1,1) double {mustBeReal,mustBeFinite}
        x (3,1) double {mustBeFinite}
        rx (3,1) double {mustBeReal,mustBeFinite,mustBePositive}
        z (3,1) double {mustBeFinite}
        rz (3,1) double {mustBeReal,mustBeFinite,mustBePositive}
        cfg (1,1) struct
    end
    for name = ["positionError","radarError","rearDistance"]
        validateattributes(cfg.(name),{'double'},{'real','scalar','finite','positive'});
    end
    for name = ["accelerationError","yawRateError","targetSpeedMax", ...
            "targetAccelerationMax","curvatureMax"]
        validateattributes(cfg.(name),{'double'},{'real','scalar','finite','nonnegative'});
    end
    for name = ["nonlinear","allowStop"]
        validateattributes(cfg.(name),{'logical'},{'scalar'});
    end
    if isfield(cfg,'flow')
        state = nrmmContinuousObserver.initialize(time,x,rx,z,rz,cfg);
        localEllipsoidOutput(state);
        return
    end
    inputs = rmfield(cfg,intersect(fieldnames(cfg),{'radar','gnss','designInputs','rearDistance'}));
    assert(isfield(cfg,'designInputs') && isequaln(inputs,cfg.designInputs) && ...
        isfield(cfg,'radar') && isfield(cfg,'gnss') && ...
        isfield(cfg.radar,'channelBounds') && isfield(cfg.gnss,'channelBounds'), ...
        'nrmmEllipsoid:design','Prepare a matching offline table with nrmmInvariantDesign.');
    assert(all(3*rx.^2<=diag(cfg.radar.prior)) && all(2*rz(1:2).^2<=diag(cfg.gnss.prior)), ...
        'nrmmEllipsoid:prior','Admission error exceeds the scheduled initial shape.');
    if cfg.curvatureMax*cfg.rearDistance >= 1
        error("nrmmEllipsoid:sideslip","Require rearDistance * curvatureMax < 1.");
    end
    state = struct('time',time,'x',x,'p',3*diag(rx.^2),'z',z, ...
        'pe',2*diag(rz(1:2).^2),'headingRadius',rz(3),'cfg',cfg, ...
        'phase',1,'tau',1,'egoTau',1);
    localEllipsoidOutput(state);
end

function [state,out] = localEllipsoidStep(state,frame)
    cfg = state.cfg;
    validateattributes(frame.time,{'double'},{'scalar','real','finite','>',state.time});
    h = frame.time-state.time;
    assert(abs(h-cfg.sampleTime)<=32*eps(max(1,abs(frame.time))), ...
        'nrmmEllipsoid:period','The gain schedule requires its design period.');
    h = cfg.sampleTime;
    [theta,i0,i1,m] = localPreintegrate(frame,h,state.time);
    if isfield(cfg,'flow')
        state = nrmmContinuousObserver.step(state,frame,theta,i0,i1);
        out = localEllipsoidOutput(state);
        return
    end
    rotation = exp(1i*theta);
    ea = cfg.accelerationError;
    er = cfg.yawRateError;
    omega = cfg.curvatureMax*cfg.targetSpeedMax;
    aMax = cfg.targetAccelerationMax;
    normal = omega*cfg.targetSpeedMax;
    lc = hypot(aMax,normal);
    jMax = omega*hypot(3*aMax,normal);

    % Compute both predictions from the same left endpoint.
    old = localEllipsoidOutput(state);
    jump = cfg.allowStop && old.speedLower <= h*aMax;
    [c,bound,used] = localCorrection(old,h,jMax,er,cfg.nonlinear && ~jump);
    if bound>cfg.radar.jerkBound
        [c,bound,used] = localCorrection(old,h,jMax,er,false);
    end
    t = [1 h h^2/2;0 1 h;0 0 1];
    xMinus = conj(rotation)*(t*state.x-[i1;i0;0]+c);
    rate = lc+m+ea;
    u0 = abs(state.x(2))+old.rx(2);
    u = u0+h*rate;
    d = abs(state.x(1))+old.rx(1)+h*u0+h^2*rate/2;
    % The heading set is propagated independently of GNSS translation.
    chord = min(2,old.headingChord+h*er);
    phase = state.phase;
    radarBounds = [er*d ea+er*u bound+er*lc jump*aMax];
    [radarBudget,radarRatios] = localBudget(cfg.radar,phase,state.tau,radarBounds);
    [egoBudget,egoRatios] = localBudget(cfg.gnss,phase,state.egoTau,ea+m*chord);
    zMinus = [state.z(1)+h*state.z(2);state.z(2)]+old.heading*[i1;i0];
    [translation,state.pe,state.egoTau,gnssRatio] = localFeedback(zMinus, ...
        cfg.gnss.phase(phase),egoBudget,frame.position,cfg.innovationFloor,"GNSS");
    state.z = [translation;rotation*old.heading];
    state.headingRadius = chord;
    [state.x,state.p,state.tau,radarRatio,state.normalizedInnovation] = ...
        localFeedback(xMinus,cfg.radar.phase(phase),radarBudget,frame.relativePosition,cfg.innovationFloor,"radar");
    state.phase = min(phase+1,numel(cfg.radar.phase));
    state.time = frame.time;
    out = localEllipsoidOutput(state);
    out.normalizedInnovation = state.normalizedInnovation;
    out.priorScales = [radarBudget;egoBudget];
    out.radarRatios = radarRatios;
    out.egoRatios = egoRatios;
    out.innovationRatios = [radarRatio;gnssRatio];
    out.nonlinearUsed = used;
    out.jerkErrorBound = bound;
    out.stopCovered = jump;
end

function out = localEllipsoidOutput(state)
    cfg = state.cfg;
    out.x = state.x;
    out.p = state.p;
    out.rx = sqrt(diag(state.p));
    if isfield(cfg,'flow')
        out.rz = [state.translationRadii;state.headingRadius];
        out.egoBound = state.egoBound;
        if isfield(state,'freeCenter')
            out.normalizedInnovation = state.normalizedInnovation;
            out.windowBudget = state.windowBudget;
            out.schedule = state.schedule;
            out.freeCenter = state.freeCenter;
        end
    else
        out.rz = [sqrt(diag(state.pe));state.headingRadius];
        out.nextPhase = state.phase;
    end
    out.tau = state.tau;
    out.egoTau = state.egoTau;
    out.egoPosition = state.z(1);
    out.egoVelocity = state.z(2);
    out.relativePosition = state.x(1);
    out.relativeVelocity = state.x(2);
    out.targetAcceleration = state.x(3);
    [out.v,out.rv,out.heading,out.headingChord] = localVelocity(state);
    out.w = out.v+out.relativeVelocity;
    out.rw = out.rv+out.rx(2);
    out.speed = abs(out.w);
    out.speedLower = max(0,out.speed-out.rw);
    if out.speedLower > cfg.targetSpeedMax
        error("nrmmEllipsoid:speed","Speed conflicts with the physical bounds.");
    end
    out.resolved = out.speedLower > 0;
    if isfield(cfg,'flow')
        out.parameterBox = nrmmTargetParameters.observe(out,cfg);
        out.upcoming = nrmmTargetParameters.hold(out.parameterBox,out,cfg);
    end
    out.ratio = NaN;
    out.ratioRadius = NaN;
    out.course = NaN;
    out.courseError = NaN;
    out.curvature = NaN;
    out.curvatureRadius = NaN;
    out.tangential = NaN;
    out.tangentialRadius = NaN;
    out.sideslip = [NaN NaN];
    out.relativeYaw = [NaN NaN];
    if ~out.resolved
        return
    end
    out.ratio = out.targetAcceleration/out.w;
    out.ratioRadius = (out.rx(3)+abs(out.ratio)*out.rw)/out.speedLower;
    out.course = angle(out.w);
    out.courseError = asin(out.rw/out.speed);
    out.curvature = imag(out.ratio)/out.speed;
    out.curvatureRadius = (out.ratioRadius+abs(out.curvature)*out.rw)/out.speedLower;
    out.tangential = out.speed*real(out.ratio);
    out.tangentialRadius = out.rx(3)+2*abs(out.targetAcceleration)*sin(out.courseError/2);
    if abs(out.tangential)>cfg.targetAccelerationMax+out.tangentialRadius
        error("nrmmEllipsoid:acceleration","Tangential acceleration conflicts with the physical bounds.");
    end
    limits = [max(-cfg.curvatureMax,out.curvature-out.curvatureRadius), ...
        min(cfg.curvatureMax,out.curvature+out.curvatureRadius)];
    if limits(1) > limits(2)
        error("nrmmEllipsoid:curvature","Curvature conflicts with the physical bounds.");
    end
    out.sideslip = asin(cfg.rearDistance*limits);
    % Unwrapped interval around the estimated course, modulo 2*pi.
    out.relativeYaw = out.course+[-1 1]*out.courseError-fliplr(out.sideslip);
end

function [v,rv,heading,chord] = localVelocity(state)
    if isfield(state.cfg,'flow')
        heading = state.z(3);
        chord = state.headingRadius;
        v = conj(heading)*state.zE(2)+state.u(2);
        rv = state.velocityRadius;
        return
    end
    r = [sqrt(diag(state.pe));state.headingRadius];
    lengthQ = abs(state.z(3));
    if abs(1-lengthQ) > r(3)
        error("nrmmEllipsoid:heading","The heading disk misses the unit circle.");
    end
    if lengthQ == 0
        heading = 1;
        chord = 2;
    else
        heading = state.z(3)/lengthQ;
        chord = min(2,sqrt((r(3)^2-(1-lengthQ)^2)/lengthQ));
    end
    v = conj(heading)*state.z(2);
    rv = r(2)+abs(state.z(2))*chord;
end

function [theta,i0,i1,m] = localPreintegrate(frame,h,start)
    dt = frame.durations;
    validateattributes(dt,{'double'},{'row','real','positive','finite','nonempty'});
    validateattributes(frame.yawRate,{'double'},{'real','finite','size',size(dt)});
    validateattributes(frame.acceleration,{'double'},{'real','finite','size',[2,numel(dt)]});
    if abs(sum(dt)-h) > 32*eps(max([1 abs(start) h]))*numel(dt)
        error("nrmmEllipsoid:interval","IMU holds must span the completed interval.");
    end
    a = complex(frame.acceleration(1,:),frame.acceleration(2,:));
    m = max(abs(a));
    theta = 0;
    i0 = 0;
    i1 = 0;
    for k = 1:numel(dt)
        z = 1i*dt(k)*frame.yawRate(k);
        if abs(z) < 1e-3
            phi1 = 1+z*(1/2+z*(1/6+z*(1/24+z/120)));
            phi2 = 1/2+z*(1/6+z*(1/24+z*(1/120+z/720)));
        else
            phi1 = expm1(z)/z;
            phi2 = (expm1(z)-z)/z^2;
        end
        change = exp(1i*theta)*a(k)*dt(k);
        i1 = i1+dt(k)*(i0+change*phi2);
        i0 = i0+change*phi1;
        theta = theta+imag(z);
    end
end

function [budget,ratios] = localBudget(design,phase,tau,localBounds)
    limits = design.channelBounds;
    validateattributes(localBounds,{'double'},{'real','finite','nonnegative','size',size(limits)});
    validateattributes(tau,{'double'},{'real','finite','scalar','nonnegative'});
    % Check omitted channels too. Clipping an overrun would lose coverage.
    assert(all(localBounds<=limits),'nrmmEllipsoid:domain', ...
        'Hold exceeds the offline disturbance envelope.');
    active = limits>0;
    ratios = reshape(localBounds(active)./limits(active),1,[]);
    w = design.phase(phase).weights;
    budget = w(1)*tau+w(2:end-1)*(ratios.^2).'+w(end);
end

function [center,shape,tau,ratio,normalized] = localFeedback(prediction,step,budget,y,floorValue,sensor)
    validateattributes(y,{'double'},{'real','finite','size',[2 1]});
    innovation = complex(y(1),y(2))-prediction(1);
    normalized = innovation/sqrt(step.s*budget);
    ratio = abs(normalized)^2;
    if ~isfinite(ratio) || ratio>1
        error("nrmmEllipsoid:innovation","%s innovation exceeds the assumed bound.",sensor);
    end
    center = prediction+step.gain*innovation;
    tau = budget*max(floorValue,1-ratio);
    shape = tau*step.pi;
    assert(isfinite(tau) && tau>0 && all(isfinite(center)) && all(isfinite(shape),'all'), ...
        'nrmmEllipsoid:nonfinite','Unrepresentable observer update.');
end

function [c,bound,used] = localCorrection(old,h,jMax,er,enabled)
    used = false;
    c = zeros(3,1);
    bound = jMax;
    if ~enabled || ~old.resolved
        return
    end
    sigma = real(old.ratio);
    omega = imag(old.ratio);
    u = 1+h*sigma;
    if u <= 0
        return
    end
    used = true;
    phase = h*omega*(1+h*sigma/2);
    arc = 1;
    if phase ~= 0
        arc = sin(phase/2)/(phase/2);
    end
    displacement = h*old.w*(1+h*sigma/2)*exp(1i*phase/2)*arc;
    velocity = old.w*u*exp(1i*phase);
    acceleration = old.w*(sigma+1i*omega*u^2)*exp(1i*phase);
    c = [displacement-h*old.w-h^2*old.targetAcceleration/2; ...
        velocity-old.w-h*old.targetAcceleration;acceleration-old.targetAcceleration];
    peak = max(1,u);
    globalBound = jMax+old.speed*peak*hypot(omega^2*peak^2,3*sigma*omega);
    s = abs(sigma);
    o = abs(omega);
    r = old.ratioRadius;
    f = @(w,a,b) w*(1+h*a)*(b^2*(1+h*a)^2+3*a*b);
    phaseError = h*(er+r)+h^2*((s+o)*r+r^2)/2;
    nominal = f(old.speed,s,o);
    localBound = f(old.speed+old.rw,s+r,o+r)-nominal+min(2,phaseError)*nominal;
    bound = min(globalBound,localBound);
end
