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
% targetPoint returns empty motion until the acquisition history resolves the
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
        if exist('nrmmObserverIntegrationKernelV2Mex','file')==3
            nativeIntegrator=@nrmmObserverIntegrationKernelV2Mex;
        else
            nativeIntegrator=[];
        end
    end
    design=target;kernelDesign=kernel;settings=integration;boundDesign=bound;integrator=nativeIntegrator;
end

function [track,motion]=localTargetPoint(track,time,position,egoHeading,cfg,relativeHeading,positionErrorRadius)
% The existing sampled high-gain target chain in inertial axes. Transform
% each relative radar position using this member's synchronized ego pose.
% In these axes the ego transport terms vanish and the absolute Cartesian
% target derivatives and inverse NRMM map are unchanged.
    if nargin<6 || isempty(relativeHeading),relativeHeading=NaN;end
    if nargin<7 || isempty(positionErrorRadius),positionErrorRadius=cfg.outputFeedback.noiseBounds(4);end
    [design,kernelDesign,settings,boundDesign,integrator]=localPointDesign(cfg);
    if isempty(track)
        assert(~isempty(position),'onlineNrmmTrackingRuntime:missingFirstReturn','Radar must initialize a track.');
        track=struct('state',[position;zeros(4,1)],'time',time,'lastReturn',time, ...
            'previousPosition',[],'previousRadius',positionErrorRadius,'positionRadii',[],'errorBound',[],'times',[],'positions',zeros(2,0),'initialized',false, ...
            'heading',egoHeading,'detections',0,'restCompatible',false,'motionBounds',[]);
    end
    [track,motion]=localTargetSample(track,time,position,egoHeading,cfg,relativeHeading,positionErrorRadius, ...
        design,kernelDesign,settings,boundDesign,integrator);
end

function [track,motion]=localTargetSample(track,time,position,egoHeading,cfg,relativeHeading,positionErrorRadius, ...
        design,kernelDesign,settings,boundDesign,integrator)
    dt=time-track.time;
    assert(dt>=0,'onlineNrmmTrackingRuntime:nonmonotonicTime','Target samples must be time ordered.');
    % A Cartesian velocity set belongs to this particular ego/target history.
    % Transport the old set before accepting a recentered high-gain error ball.
    if ~isfield(track,'velocityBounds') || ~track.initialized
        track.velocityBounds=zeros(2,0);
    end
    if ~isfield(track,'acquiredAt'),track.acquiredAt=NaN;end
    if time-track.lastReturn>settings.sensor.radar.maximumTrackCoastDuration
        track.initialized=false;track.restCompatible=false;track.times=zeros(1,0);track.positions=zeros(2,0);track.positionRadii=zeros(1,0);
        track.velocityBounds=zeros(2,0);
    end
    if ~isfield(track,'arcAnchors') || isempty(track.times)
        track.arcAnchors=nan(4,3);
    end
    if ~isfield(track,'arcClock') || isempty(track.times),track.arcClock=nan(3,1);end
    triple=zeros(4,0);
    if ~isempty(position)
        sample=[time;position(:);positionErrorRadius];
        [track.arcAnchors,triple]=localArcAnchors(track.arcAnchors,sample,design.domain.yawRateMaximum);
    end
    if ~isfield(track,'errorBound')
        track.errorBound=[];
    elseif ~track.initialized
        track.errorBound=track.errorBound([]);
    end
    if ~isfield(track,'speedAnchor')
        track.speedAnchor=[];
    elseif ~track.initialized
        track.speedAnchor=track.speedAnchor([]);
    end
    if ~isfield(track,'positionBounds') || time-track.lastReturn>settings.sensor.radar.maximumTrackCoastDuration
        track.positionBounds=[];
        track.speedUpper=design.domain.speedMaximum;track.restBounds=[];
        if track.initialized && ~isempty(track.errorBound)
            r=track.errorBound(1).targetComponents(1);
            track.positionBounds=track.state(1:2)+[-r,r];
        end
    end
    if ~isfield(track,'restBounds'),track.restBounds=[];end
    if ~isempty(track.positionBounds) && dt>0
        accelerationUpper=design.domain.scalarAccelerationMaximum;
        if track.initialized && ~isempty(track.motionBounds),accelerationUpper=track.motionBounds(2,1);end
        movingTime=dt;
        if accelerationUpper<0,movingTime=min(dt,track.speedUpper/(-accelerationUpper));end
        travel=track.speedUpper*movingTime+.5*accelerationUpper*movingTime^2;
        displacement=travel*[-ones(2,1),ones(2,1)];
        if ~isempty(track.errorBound)
            deviation=dt*track.errorBound(1).targetComponents(2)+.5*design.domain.accelerationNormBound*dt^2;
            step=dt*track.state(3:4);
            displacement(:,1)=max(displacement(:,1),step-deviation);
            displacement(:,2)=min(displacement(:,2),step+deviation);
        end
        track.positionBounds=track.positionBounds+displacement;
        track.speedUpper=min(design.domain.speedMaximum,max(0,track.speedUpper+dt*accelerationUpper));
    end
    if ~isempty(position)
        measuredBox=position+[-positionErrorRadius,positionErrorRadius];
        if isempty(track.positionBounds)
            track.positionBounds=measuredBox;
        else
            track.positionBounds(:,1)=max(track.positionBounds(:,1),measuredBox(:,1));
            track.positionBounds(:,2)=min(track.positionBounds(:,2),measuredBox(:,2));
        end
    end
    capacity=settings.sensor.radar.motionWindowSamples;
    if dt>0 && track.initialized
        reference=track.previousPosition;detected=~isempty(reference);
        if ~detected,reference=track.state(1:2);end
        measurement=struct('yawRate',0,'gnssVelocity',zeros(2,1),'bodyAcceleration',zeros(2,1), ...
            'radarDetectionAvailable',detected,'correspondence',struct('rotationVector',[1;0]), ...
            'lateralVelocity',0);
        packed=[zeros(6,1);track.state;reference;0];
        count=max(1,ceil(dt/settings.observer.runtime.integrationStepMaximum-1e-9));
        if ~isempty(integrator)
            [states,first]=integrator(packed,measurement,kernelDesign,dt/count,count);
        else
            [states,first]=nrmmObserverVectorField("integrate",packed,measurement,kernelDesign,dt/count,count);
        end
        track.errorBound=nrmmPositionErrorBound("inertialTarget",track.errorBound(1),states,first, ...
            detected,track.previousRadius,dt/count,boundDesign);
        track.state=states(7:12,end);
    elseif dt>0
        track.state(1:2)=track.state(1:2)+dt*track.state(3:4);
    end
    initialRadii=[];
    if ~coder.target('MATLAB')
        % These temporaries have numeric types even before the second return.
        chord=zeros(2,1);chordNoise=0;accelerationMax=design.domain.accelerationNormBound;
        span=0;speedUpper=track.speedUpper;yawRate=design.domain.yawRateMaximum;
        weights=zeros(3,0);
    end
    if ~isempty(position)
        track.detections=track.detections+1;
        track.lastReturn=time;
        track.lastReturnHeading=atan2(sin(egoHeading+relativeHeading),cos(egoHeading+relativeHeading));
        if ~isempty(track.times) && time==track.times(end)
            track.positions(:,end)=position;track.positionRadii(end)=positionErrorRadius;
        else
            track.times=[track.times,time];track.positions=[track.positions,reshape(position,2,1)];
            track.positionRadii=[track.positionRadii,positionErrorRadius];
        end
        minimum=settings.initialization.minimumRadarSamples;
        keep=max(1,numel(track.times)-capacity+1):numel(track.times);
        count=numel(keep);
        track.times=track.times(keep);track.positions=track.positions(:,keep);track.positionRadii=track.positionRadii(keep);
        center=mean(track.positions,2);
        noise=cfg.outputFeedback.noiseBounds(4);
        track.restCompatible=count>=minimum && max(vecnorm(track.positions-center))<=noise;
        displacement=position-track.positions(:,1);
        resolved=norm(displacement)>2*noise;

        if count>=2
            span=track.times(end)-track.times(1);
            chord=displacement/span;
            accelerationMax=design.domain.accelerationNormBound;
            chordNoise=(track.positionRadii(1)+track.positionRadii(end))/span;
            % At any time in this window, velocity differs from the true
            % secant by at most accelerationMax*span/2 (integrate |t-s|).
            speedUpper=min(design.domain.speedMaximum,norm(chord)+chordNoise+accelerationMax*span/2);
            yawRate=min(design.domain.yawRateMaximum, ...
                speedUpper*sin(design.domain.sideslipMaximum)/design.domain.rearAxleDistance);
            accelerationMax=min(accelerationMax,hypot(design.domain.scalarAccelerationMaximum,speedUpper*yawRate));
        end

        if ~track.initialized
            % Bootstrap on measured displacement. The first position alone
            % leaves both Cartesian derivatives and body heading unresolved.
            t=track.times-mean(track.times);velocity=zeros(2,1);
            if resolved && numel(t)>1
                velocity=track.positions*t.'/sum(t.^2);
            end
            track.state=[center+t(end)*velocity;velocity;zeros(2,1)];
            if resolved && count>=minimum
                % Fit position, velocity and acceleration at the last return.
                % Scaling the sample times keeps the small LS system conditioned.
                tau=(track.times(:)-track.times(end))/span;
                basis=[ones(size(tau)),tau,tau.^2/2];
                weights=basis\eye(count);
                coefficients=weights*(track.positions-center).';
                acceleration=coefficients(3,:).'/span^2;
                if norm(acceleration)>design.domain.accelerationNormBound
                    acceleration=acceleration*(design.domain.accelerationNormBound/norm(acceleration));
                end
                % Refit position and velocity for the projected acceleration.
                % Centered times also cover irregular return spacing.
                meanVelocity=velocity-.5*acceleration*sum(t.^3)/sum(t.^2);
                endPosition=center+t(end)*meanVelocity+.5*acceleration*(t(end)^2-mean(t.^2));
                track.state=reshape([endPosition;meanVelocity+t(end)*acceleration;acceleration],6,1);
                track.heading=atan2(displacement(2),displacement(1));
                track.initialized=true;
            elseif track.restCompatible && isfinite(relativeHeading)
                % A stationary position window cannot identify body heading.
                track.state=[center;zeros(4,1)];
                track.initialized=true;
            end
            if track.initialized
                % Until reacquisition, the controller propagates the last
                % target with its persistent-parameter bounds. A newly
                % initialized track starts its own parameter intersection.
                track.motionBounds=[];
                track.acquiredAt=time;
                velocityRadius=norm(track.state(3:4)-chord)+chordNoise+accelerationMax*span/2;
                accelerationRadius=norm(track.state(5:6))+accelerationMax;
                % The Taylor acceleration bound applies only if the whole
                % window preceded absorption; the velocity bound includes rest.
                if resolved && norm(track.state(3:4))-velocityRadius>accelerationMax*span
                    jerk=hypot(speedUpper*yawRate^2,3*design.domain.scalarAccelerationMaximum*yawRate);
                    midpointTime=track.times-(track.times(1)+span/2);
                    remainder=track.positionRadii+jerk*abs(midpointTime).^3/6;
                    accelerationRadius=min(accelerationRadius, ...
                        abs(weights(3,:))*remainder.'/span^2+jerk*span/2);
                end
                initialRadii=[norm(track.state(1:2)-position)+positionErrorRadius;velocityRadius;accelerationRadius];
            end
        end
    else
        resolved=false;
    end
    track.time=time;track.previousPosition=position;track.previousRadius=positionErrorRadius;
    if ~track.initialized
        motion=[];
        return
    end
    domain=design.domain;domain.rearAxleDistance=cfg.target.rearAxleDistance;
    ego=struct('bodyVelocity',zeros(2,1),'yawRate',0);
    [~,estimate]=nrmmObserverVectorField("targetDerivative",track.state,ego,domain);
    if ~isempty(position) && isfinite(track.lastReturnHeading)
        track.heading=track.lastReturnHeading;
    elseif resolved && ~track.restCompatible && ~estimate.regularizationActive && estimate.targetSpeed>0
        track.heading=estimate.targetRelativeHeading;
    end
    if isempty(track.errorBound)
        assert(numel(initialRadii)==3,'An initialized target needs its acquisition error radii.');
        packed=[zeros(6,1);track.state;position;0];
        track.errorBound=nrmmPositionErrorBound("inertialTarget",[],packed,[],true,positionErrorRadius,0,boundDesign,reshape(initialRadii,3,1));
    end
    velocity=track.state(3:4);
    velocityRadius=track.errorBound(1).targetComponents(2);
    velocityBox=velocity+[-velocityRadius,velocityRadius];
    if ~isempty(position) && numel(track.times)>1
        % Each secant encloses the final velocity in an inertial disk.
        spans=time-track.times(1:end-1);
        chords=(position-track.positions(:,1:end-1))./spans;
        widths=(positionErrorRadius+track.positionRadii(1:end-1))./spans+accelerationMax*spans/2;
        diskRadius=min(vecnorm(velocity-chords)+widths);
        track.errorBound(1).targetComponents(2)=min(velocityRadius,diskRadius+64*eps(max(1,diskRadius)));
        velocityBox=[max(velocityBox(:,1),max(chords-widths,[],2)), ...
            min(velocityBox(:,2),min(chords+widths,[],2))];
    end
    components=track.errorBound(1).targetComponents;
    if ~isempty(track.velocityBounds)
        travel=dt*design.domain.accelerationNormBound;
        velocityBox=[max(velocityBox(:,1),track.velocityBounds(:,1)-travel), ...
            min(velocityBox(:,2),track.velocityBounds(:,2)+travel)];
    end
    pad=64*eps(max([1;abs(velocityBox(:));abs(velocity)]));
    track.velocityBounds=velocityBox+[-pad,pad];
    if any(track.velocityBounds(:,1)>track.velocityBounds(:,2))
        motion=[];return
    end
    speed=norm(track.state(3:4));
    track.speedUpper=min(track.speedUpper,speed+components(2));
    track.positionBounds(:,1)=max(track.positionBounds(:,1),track.state(1:2)-components(1));
    track.positionBounds(:,2)=min(track.positionBounds(:,2),track.state(1:2)+components(1));
    % For constant sideslip, the yaw-rate premise applies at every speed
    % attained on this track. The measured chord also lower-bounds the
    % peak speed during its window, including windows ending at rest.
    speedLower=max(0,speed-components(2));
    if numel(track.times)>1
        travelLower=norm(track.positions(:,end)-track.positions(:,1))-sum(track.positionRadii([1,end]));
        speedLower=max(speedLower,travelLower/(track.times(end)-track.times(1)));
    end
    slipMaximum=domain.sideslipMaximum;
    if speedLower>0
        slipMaximum=min(slipMaximum,asin(min(1,domain.rearAxleDistance*domain.yawRateMaximum/speedLower)));
    end
    domainLimits=[domain.scalarAccelerationMaximum,slipMaximum];
    bounds=[-domainLimits;domainLimits];
    if ~isempty(position)
        [track.speedAnchor,bounds(:,1)]=localChordAcceleration(track,domain,bounds(:,1),capacity);
    end
    % While motion is certain the Cartesian inverse bounds the persistent
    % parameters. At possible absorption zero derivatives give no new
    % information about their values before the stop.
    if speed>components(2)
        limits=nrmmControllerErrorBounds("targetParameters",track.state(3:4),track.state(5:6),components(2),components(3),0);
        acceleration=sum(track.state(3:4).*track.state(5:6))/speed;
        a=acceleration+[-1;1]*limits.speedRateErrorBound;
        beta=asin(max(-1,min(1,domain.rearAxleDistance*limits.curvatureInterval)));
        bounds(1,:)=max(bounds(1,:),[a(1),beta(1)]);
        bounds(2,:)=min(bounds(2,:),[a(2),beta(2)]);
    end
    if ~isempty(triple)
        [bounds,track.arcClock]=nrmmControllerErrorBounds("circleParameters",triple,domain,bounds,track.arcClock);
    end
    if ~isempty(track.motionBounds)
        bounds(1,:)=max(bounds(1,:),track.motionBounds(1,:));
        bounds(2,:)=min(bounds(2,:),track.motionBounds(2,:));
    end
    track.motionBounds=bounds;
    if any(track.motionBounds(1,:)>track.motionBounds(2,:))
        motion=[];
        return
    end
    motion=[track.heading;estimate.targetSpeed;estimate.targetScalarAcceleration;estimate.targetSideslip];
    if track.restCompatible
        % Conditional pose enclosure of the absorbing model. Its position
        % transition is the identity. Keep the moving enclosure separately
        % until the measurements actually rule out motion.
        if isempty(track.restBounds)
            track.restBounds=track.positionBounds;
        elseif ~isempty(position)
            track.restBounds=[max(track.restBounds(:,1),position-positionErrorRadius), ...
                min(track.restBounds(:,2),position+positionErrorRadius)];
        end
        if any(track.restBounds(:,1)>track.restBounds(:,2))
            track.restCompatible=false;
        else
            motion(2:4)=0;
        end
    end
    if ~track.restCompatible,track.restBounds=[];end
end

function [anchors,triple]=localArcAnchors(anchors,sample,yawRate)
    % Keep the first position and two successively longer baselines. The
    % middle return stays separated from both endpoints without a history fit.
    triple=zeros(4,0);t=sample(1);
    if any(~isfinite(anchors(1,:)))
        anchors=repmat(sample,1,3);return
    end
    if yawRate*(t-anchors(1,1))>=pi
        anchors=[anchors(:,2:3),sample];
    end
    if anchors(1,1)==anchors(1,2)
        anchors(:,2:3)=[sample,sample];return
    end
    if t>anchors(1,2) && yawRate*(t-anchors(1,1))<pi
        triple=[anchors(:,1:2),sample];
    end
    if t-anchors(1,1)>=2*(anchors(1,3)-anchors(1,1))
        anchors(:,2:3)=[anchors(:,3),sample];
    end
end

function [anchor,interval]=localChordAcceleration(track,domain,interval,capacity)
    % On a moving constant-A track, mean speed is speed at the midpoint.
    anchor=track.speedAnchor;
    duration=track.times(end)-track.times(1);
    halfTurn=domain.yawRateMaximum*duration/2;
    if duration<=0 || halfTurn>=pi/2,return;end
    chord=norm(track.positions(:,end)-track.positions(:,1));
    allowance=sum(track.positionRadii([1,end]))+16*eps(max(1,max(abs(track.positions(:,[1,end])),[],'all')));
    lower=(chord-allowance)/duration;
    % If the target could have stopped, mean speed need not equal midpoint
    % speed. The end speed is at least the mean minus max|A|*duration/2.
    if lower<=domain.scalarAccelerationMaximum*duration/2,return;end
    upper=(chord+allowance)/(duration*cos(halfTurn));
    midpoint=track.times(1)+duration/2;
    if ~isempty(anchor) && midpoint>anchor(1).time
        elapsed=midpoint-anchor(1).time;
        interval=[max(interval(1),(lower-anchor(1).upper)/elapsed); ...
                  min(interval(2),(upper-anchor(1).lower)/elapsed)];
    end
    % A short acquisition chord can have a loose speed bound. Use the
    % first full-window chord as the reference once it becomes available.
    fullWindow=numel(track.times)==capacity;
    if isempty(anchor) || (fullWindow && isfield(anchor,'fullWindow') && ~anchor(1).fullWindow)
        anchor=struct('time',midpoint,'lower',lower,'upper',upper,'fullWindow',fullWindow);
    end
end

function runtime = localResetTarget(runtime,physicalState,history)
% localResetTarget Reinitialize the acquired target without changing ego states.
    validateattributes(physicalState,{'double'},{'vector','numel',6,'finite','real'});
    physicalState = physicalState(:);
    runtime.targetState = physicalState;
    runtime.targetOutputPredictor = physicalState(1:2);
    runtime.lastRadarTime = NaN;
    runtime.positionErrorBound = nrmmPositionErrorBound("reset", ...
        runtime.positionErrorBound,localBoundState(localPackState(runtime)));
    if nargin>2 && ~isempty(history)
        assert(all(history.time<=runtime.currentTime), ...
            'onlineNrmmTrackingRuntime:futureHistory','A target reset cannot use future observations.');
        runtime.positionErrorBound.targetHistory=history;
    end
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
    if isfield(options,"targetMeasurementHistory")
        for historyInput = options.targetMeasurementHistory(:).'
            if historyInput.time > initialTime
                error("onlineNrmmTrackingRuntime:futureHistory","Initialization cannot use future observations.");
            end
            if historyInput.radarDetectionAvailable
                runtime.positionErrorBound.targetHistory = nrmmTargetHistory("sensor", ...
                    runtime.positionErrorBound.targetHistory,historyInput,observerDesign);
            end
        end
    end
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

function [runtime, output] = localStep(runtime, frame, publishCurrent)
    if nargin<3,publishCurrent = false;end
    observerInput = localSynchronizedInput(frame, runtime);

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
        output = localOutput(outputRuntime,observerInput);
    end
    runtime.positionVelocity=nrmmObserverVectorField("positionVelocity", "predict",runtime.positionVelocity, ...
        observerInput.bodyAcceleration,runtime.yawEstimate,runtime.positionErrorBound.yaw, ...
        runtime.observerDesign,runtime.positionErrorBound.holdBounds);
    [state, intervalAudit, runtime.positionErrorBound] = localRungeKuttaInterval( ...
        localPackState(runtime), observerInput, runtime);
    [runtime.bodyVelocityEstimate, ...
        runtime.positionEstimate, runtime.gnssPositionPredictor, ...
        runtime.targetState, runtime.targetOutputPredictor, runtime.yawEstimate] = ...
        localUnpackState(state);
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

function [nextState, intervalAudit, positionErrorBound] = localRungeKuttaInterval( ...
        state, observerInput, runtime)
    nextState = state;
    intervalAudit = localOperatingDomainAudit( ...
        nextState, runtime, "interval-start", observerInput);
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
    if exist("nrmmObserverIntegrationKernelV2Mex","file")==3
        [states,firstDerivatives] = nrmmObserverIntegrationKernelV2Mex(state,measurement,kernelDesign,step,runtime.integrationSubstepCount);
    else
        [states,firstDerivatives] = nrmmObserverVectorField("integrate",state,measurement,kernelDesign,step,runtime.integrationSubstepCount);
    end
    for substepIdx = 1:runtime.integrationSubstepCount
        previousState = states(:,substepIdx);
        nextState = states(:,substepIdx+1);
        first = firstDerivatives(:,substepIdx);
        positionErrorBound = nrmmPositionErrorBound("advance",positionErrorBound, ...
            observerInput,localBoundState(previousState), ...
            localBoundState(nextState), ...
            localBoundState(first),step);
        substepAudit = localOperatingDomainAudit( ...
            nextState, runtime, ...
            "substep-" + string(substepIdx) + "-accepted", ...
            observerInput);
        intervalAudit = localMergeDomainAudits( ...
            intervalAudit, substepAudit);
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
    % Retain every received sensor sample, including between control decisions.
    % These are measurements, not reconstructed GNSS velocity observations.
    value=[observerInput.gnssPosition;observerInput.bodyAcceleration;observerInput.yawRate; ...
        observerInput.radarRelativePosition];
    if ~observerInput.radarDetectionAvailable,value(6:7)=NaN;end
    if ~isfield(runtime,'measurementHistory')
        runtime.measurementHistory=struct('time',zeros(1,0),'value',zeros(7,0));
    end
    history=runtime.measurementHistory;
    if ~isempty(history.time) && abs(history.time(end)-observerInput.time)<1e-10
        history.value(:,end)=value;
    else
        history.time(end+1)=observerInput.time;history.value(:,end+1)=value;
    end
    runtime.measurementHistory=history;
    runtime.lastInputSampleTime = observerInput.time;
    runtime.lastGnssTime = observerInput.time;
    runtime.lastImuTime = observerInput.time;
    runtime.lastGyroscopeTime = observerInput.time;
    if observerInput.radarDetectionAvailable,runtime.lastRadarTime=observerInput.time;end
end

function observerInput = localSynchronizedInput(frame, runtime)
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
    posterior=nrmmObserverVectorField("positionVelocity", "measure",runtime.positionVelocity, ...
        observerInput.gnssPosition,design.sensors.positionNoiseMaximum);
    observerInput.positionVelocity=posterior;
    observerInput.gnssVelocity=posterior.point(3:4); % Derived estimate, not a GNSS channel.
    observerInput.velocityErrorMaximum=posterior.velocityRadius;
    observerInput.velocitySource="position-history-and-imu";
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
