function [value,clock] = nrmmControllerErrorBounds(action, varargin)
%nrmmControllerErrorBounds Publish state-time enclosures for control.
%
%   output = nrmmControllerErrorBounds("publish", output, bound, input, design)
%       The comparison state bounds yaw, body velocity and [rho; q; s]. Absolute
%       position also uses the timestamped GNSS ball and the true speed domain.
%       These are current estimation bounds, not a prediction-horizon certificate.
%   observation = nrmmControllerErrorBounds("footprintObservation", track, root, limits, domain)
%       Publish two position observations with their errors and the
%       corresponding NRMM speed interval for the material-corner map.
%   bounds = nrmmControllerErrorBounds("targetParameters", velocity, acceleration, ...
%       velocityRadius, accelerationRadius, frameRotationRadius)
%       The true target velocity and acceleration lie within velocityRadius and
%       accelerationRadius (norms) of the estimates velocity and acceleration, given
%       in one frame whose orientation errs by at most frameRotationRadius (rad).
%       Speed, speed-rate and normal acceleration do not depend on the frame. The
%       NRMM parameters of the true state, relative to the estimate's own
%       (speed |v|, course atan2(v), speed-rate v'a/|v|), satisfy
%       speedErrorBound      |V - |v|| <= velocityRadius;
%       courseErrorBound     frameRotationRadius + asin(velocityRadius/|v|), or
%       pi when the velocity ball contains rest;
%       speedRateErrorBound  |A - v'a/|v|| <= accelerationRadius + 2|a| sin(theta/2),
%       theta the course bound of the frame itself;
%       curvatureInterval    [lo; hi] of the normal acceleration over the speed
%       squared, a_N/V^2, over both balls, or [-Inf; Inf] when
%       the velocity ball contains rest.
%       For vector error boxes, supply the Euclidean norms of their half-widths as
%       velocityRadius and accelerationRadius; a component radius alone is insufficient.

    clock=nan(3,1);
    switch string(action)
        case "publish"
            value = localPublish(varargin{1}, varargin{2}, varargin{3}, varargin{4});
        case "circleParameters"
            [value,clock] = localCircleParameters(varargin{:});
        case "footprintObservation"
            value = localFootprintObservation(varargin{:});
        case "targetParameters"
            value = localTargetParameterBounds(varargin{:});
        otherwise
            error("nrmmControllerErrorBounds:invalidAction", ...
                "Unknown NRMM controller-bound operation.");
    end
end

function [bounds,clock]=localCircleParameters(samples,domain,bounds,clock)
    % Columns contain time, measured inertial x/y and Euclidean disk radius.
    if nargin<4,clock=nan(3,1);end
    dt=diff(samples(1,:));
    if any(dt<=0) || sum(dt)*domain.yawRateMaximum>=pi,return;end
    y=samples(2:3,:);r=samples(4,:)+32*eps(max(1,max(abs(y),[],'all')));
    a=y(:,2)-y(:,1);b=y(:,3)-y(:,2);
    lengths=[norm(a),norm(b),norm(a+b)];
    noise=[r(1)+r(2),r(2)+r(3),r(1)+r(3)];
    lower=lengths-noise;upper=lengths+noise;
    if any(lower<=0),return;end
    twiceArea=a(1)*b(2)-a(2)*b(1);
    areaError=r*lengths([2,3,1]).'+r(1)*r(2)+r(2)*r(3)+r(3)*r(1);
    inverse=2./[prod(lower),prod(upper)];
    range=(twiceArea+[-areaError;areaError])*inverse;
    axle=domain.rearAxleDistance;
    beta=asin(max(-1,min(1,axle*[min(range,[],'all');max(range,[],'all')])));
    bounds(:,2)=[max(bounds(1,2),beta(1));min(bounds(2,2),beta(2))];
    if bounds(1,2)>bounds(2,2) || lower(2)/dt(2)<=domain.scalarAccelerationMaximum*dt(2)/2,return;end
    % The final chord rules out absorption. Both mean arc speeds are
    % therefore the speeds at the midpoints of their respective intervals.
    k=sin(bounds(:,2))/axle;
    lowK=max([0;k(1);-k(2)]);highK=max(abs(k));
    arcLo=lower(1:2).*localArcRatio(lowK*lower(1:2)/2);
    arcHi=upper(1:2).*localArcRatio(highK*upper(1:2)/2);
    meanLo=arcLo./dt;meanHi=arcHi./dt;
    acc=2*[meanLo(2)-meanHi(1);meanHi(2)-meanLo(1)]/sum(dt);
    bounds(:,1)=[max(bounds(1,1),acc(1));min(bounds(2,1),acc(2))];
    % The speed at a fixed observed midpoint and A specify one affine
    % clock throughout the moving arc. A later chord cuts that same strip.
    midpoint=(samples(1,2)+samples(1,3))/2;
    if ~isfinite(clock(1))
        clock=[midpoint;meanLo(2);meanHi(2)];
    elseif midpoint>clock(1)
        elapsed=midpoint-clock(1);
        a=([meanLo(2);meanHi(2)]-clock([3;2]))/elapsed;
        bounds(:,1)=[max(bounds(1,1),a(1));min(bounds(2,1),a(2))];
        v=[meanLo(2);meanHi(2)]-elapsed*bounds([2,1],1);
        clock(2:3)=[max(clock(2),v(1));min(clock(3),v(2))];
    end
end

function ratio=localArcRatio(x)
    x=min(1,x);ratio=ones(size(x));moving=x>0;
    ratio(moving)=asin(x(moving))./x(moving);
end

function obs=localFootprintObservation(track,root,limits,domain)
    speed=root(4);
    obs=struct('speed',[speed;speed],'headingRadius',0,'courseOffsets',limits(:,2),'current',[],'radius',0,'previous',[],'previousRadius',0,'span',0, ...
        'positionBounds',zeros(2,0),'chords',zeros(4,0));
    if isfield(track,'errorBound') && ~isempty(track.errorBound)
        radius=track.errorBound(1).targetComponents(2);
        if isfield(track,'state')
            velocity=track.state(3:4);speed=norm(velocity);
            course=atan2(velocity(2),velocity(1));
            halfWidth=pi;
            if speed>radius,halfWidth=asin(min(1,radius/speed));end
            referenceCourse=root(3)+mean(limits(:,2));
            courseRadius=halfWidth+abs(angle(exp(1i*(course-referenceCourse))));
            if isfield(track,'velocityBounds') && ~isempty(track.velocityBounds)
                box=track.velocityBounds;
                nearest=max(0,max(box(:,1),-box(:,2)));
                corners=box([1,3,1,3])+1i*box([2,2,4,4]);
                vRange=[norm(nearest);max(abs(corners))];
                if vRange(1)>0
                    % A convex box excluding zero subtends a single arc
                    % about its center, including across the angle cut.
                    middle=complex(mean(box(1,:)),mean(box(2,:)));
                    offsets=angle(corners./middle);
                    center=angle(middle)+(min(offsets)+max(offsets))/2;
                    width=(max(offsets)-min(offsets))/2;
                    courseRadius=min(courseRadius,width+abs(angle(exp(1i*(center-referenceCourse)))));
                end
            else
                vRange=[0;Inf];
            end
            obs.speed=[max([0,speed-radius,vRange(1)]);min([track.speedUpper,speed+radius,vRange(2)])];
            obs.headingRadius=min(pi,courseRadius+diff(limits(:,2))/2);
            if isfield(track,'lastReturnHeading') && isfinite(track.lastReturnHeading) && track.lastReturn==track.time
                obs.headingRadius=min(obs.headingRadius,abs(angle(exp(1i*(track.lastReturnHeading-root(3))))));
            end
            % Keep the direct course constraint when body heading and slip
            % have been projected separately from the same velocity disk.
            obs.courseOffsets=[max(limits(1,2)-obs.headingRadius,mean(limits(:,2))-courseRadius); ...
                min(limits(2,2)+obs.headingRadius,mean(limits(:,2))+courseRadius)];
        else
            obs.speed=[max(0,speed-radius);min(track.speedUpper,speed+radius)];
        end
    end
    if speed>0 && isfield(track,'arcClock') && all(isfinite(track.arcClock)) && track.time>=track.arcClock(1)
        % Absorption clips the affine clock at zero. The epoch stays fixed.
        elapsed=track.time-track.arcClock(1);
        interval=max(0,track.arcClock(2:3)+elapsed*limits(:,1));
        obs.speed=[max(obs.speed(1),interval(1));min(obs.speed(2),interval(2))];
    end
    if ~isfield(track,'times') || isempty(track.times) || track.times(end)~=track.time,return;end
    obs.current=track.positions(:,end);obs.radius=track.positionRadii(end);
    if numel(track.times)<2,return;end
    obs.previous=track.positions(:,1);obs.previousRadius=track.positionRadii(1);
    obs.span=track.time-track.times(1);
    if obs.span<=0 || speed==0,return;end

    % A chord of length S*sinc(kappa*S/2) spans S meters of arc.
    % Before absorption V_end=S/T+A*T/2. Clipping also encloses zero
    % when braking ends inside the measured interval.
    t=obs.span;chordLength=norm(obs.current-obs.previous);
    noise=obs.radius+obs.previousRadius+16*eps(max([1;abs(obs.current);abs(obs.previous)]));
    yawRate=max(abs(sin(limits(:,2))))/root(7)*(obs.speed(2)+max(0,-limits(1,1))*t);
    if isfield(domain,'yawRateMaximum'),yawRate=min(yawRate,domain.yawRateMaximum);end
    turn=yawRate*t/2;
    lower=max(0,(chordLength-noise)/t+limits(1,1)*t/2);
    if turn<pi
        chordRatio=1;if turn>0,chordRatio=sin(turn)/turn;end
        upperArc=(chordLength+noise)/chordRatio;
        upper=max(0,upperArc/t+limits(2,1)*t/2);
        obs.speed(2)=min(obs.speed(2),upper);
    end
    obs.speed(1)=max(obs.speed(1),lower);
    if obs.speed(1)>obs.speed(2)
        % An empty auxiliary clock interval supplies no measurement witness.
        obs.previous=[];
        return
    end
    if isfield(track,'positionBounds'),obs.positionBounds=track.positionBounds;end
    if isfield(track,'arcAnchors') && ~isempty(track.arcAnchors)
        % Each column describes the same current position and unit course.
        % Preserve the displacement and disk radius in this member's axes.
        anchors=track.arcAnchors;
        age=track.time-anchors(1,:);
        use=isfinite(age) & age>0 & age~=obs.span & [true,diff(age)~=0];
        obs.chords=[age(use);anchors(2:3,use)-obs.current;anchors(4,use)];
    end
end

%% State-time enclosures published to the controller

function output = localPublish(output, bound, input, design)

    if isfield(input,"velocityErrorMaximum")
        design.sensors.velocityNoiseMaximum=input.velocityErrorMaximum;
    end
    age = max(0.0, output.stateTime-input.time);
    egoPosition = norm(output.egoPositionInertial-input.gnssPosition) ...
        + design.sensors.positionNoiseMaximum ...
        + design.operatingDomain.egoSpeedMaximum*age;
    egoYawRate = design.operatingDomain.egoYawRateMaximum+abs(input.yawRate);
    if isfinite(bound.holdBounds.yawAcceleration)
        egoYawRate = min(egoYawRate, design.sensors.gyroscopeNoiseMaximum ...
            + bound.holdBounds.yawAcceleration*age);
    elseif age == 0.0
        egoYawRate = design.sensors.gyroscopeNoiseMaximum;
    end
    velocityBounds = localVelocityBounds(output, bound, input, design, age);
    egoBounds = [egoPosition; egoPosition; bound.yaw; velocityBounds; egoYawRate];
    egoAvailable = bound.egoValid && bound.orientationSet.valid && all(isfinite(egoBounds));
    if ~egoAvailable
        egoBounds(:) = inf;
    end
    % These separate channels do not depend on an absolute orientation set.
    % An empty yaw intersection makes the full controller vector unavailable,
    % while retaining valid body-velocity, GNSS-position and gyro enclosures.
    output.egoPositionErrorBound = egoPosition;
    output.egoYawErrorBound = bound.yaw;
    output.egoBodyVelocityErrorBound = bound.bodyVelocity;
    output.egoYawRateErrorBound = egoYawRate;
    if ~bound.egoValid
        output.egoPositionErrorBound = Inf;
        output.egoBodyVelocityErrorBound = Inf;
        output.egoYawRateErrorBound = Inf;
    end
    output.controllerStateErrorBound = egoBounds;
    output.controllerErrorBoundSource = "nrmm-state-time-enclosure";
    output.controllerErrorBound = localCertificate( ...
        "ego-state-v1", output.stateTime, egoBounds, egoAvailable, bound.scope);
    if egoAvailable && isfield(output,'egoYaw') && isfield(output,'egoBodyVelocity') ...
            && isfield(input,'gnssVelocity')
        noise=design.sensors.velocityNoiseMaximum;
        if age>0,noise=noise+bound.holdBounds.acceleration*age;end
        if isfinite(noise)
            angle=output.egoYaw;rotation=[cos(angle),sin(angle);-sin(angle),cos(angle)];
            velocity=rotation*input.gnssVelocity(:);
            remainder=norm(velocity)*bound.yaw^2/2;
            offset=abs(velocity-output.egoBodyVelocity(:))+remainder;
            generator=zeros(6,8);
            generator(1:3,1:3)=diag(egoBounds(1:3));
            % The same yaw error rotates the inferred body velocity in the
            % opposite direction. Boxing these coordinates independently
            % loses the near cancellation in inertial velocity and course.
            generator(4:5,3)=[velocity(2);-velocity(1)]*bound.yaw;
            generator(4:5,4:5)=noise*eye(2);
            generator(4:5,6:7)=diag(offset);generator(6,8)=egoYawRate;
            output.controllerErrorBound.generator=generator;
            output.controllerErrorBound.generatorConvention="commonPoseColumnsFirst";
            % Preserve the factors as well as their evaluation at this
            % sample. A controller must not carry -vx*deltaYaw unchanged to
            % a prediction node whose longitudinal velocity is different.
            % The residual is separate from sensor noise and the Taylor
            % remainder; none is silently scaled with vehicle speed.
            output.controllerErrorBound.velocityGeometry=struct( ...
                'kind',"rotatedInertialVelocityEstimate-v2",'referenceVelocity',output.egoBodyVelocity(:), ...
                'measurementOffset',velocity-output.egoBodyVelocity(:), ...
                'noiseRadius',noise,'yawRadius',bound.yaw, ...
                'scope',"currentMeasurementGeometry; future residual budgets require an observer prediction");
        end
    end

    if isempty(output.targetEstimate)
        return;
    end
    domain = design.target.domain;
    rotationError = 2*sin(min(bound.yaw, pi)/2);
    target = output.targetEstimate;
    components = bound.targetComponents;
    range = min(bound.trueRangeMaximum, norm(target.relativePosition));
    positionRadius = egoPosition+components(1)+range*rotationError;
    velocityRadius = components(2) ...
        + min(domain.speedMaximum, norm(target.targetVelocity))*rotationError;
    accelerationRadius = components(3) ...
        + min(domain.accelerationNormBound, norm(target.targetAcceleration))*rotationError;
    speed = norm(target.targetVelocity);
    courseRadius = pi;
    if components(2) < speed
        courseRadius = asin(min(1.0, components(2)/speed));
    end
    yawRateRadius = domain.yawRateMaximum+abs(target.targetYawRate);
    sideslipRadius = domain.sideslipMaximum+abs(target.targetSideslip);
    if components(2) < speed
        % Compare projected normal accelerations at the estimated speed.
        % Projection onto each physical interval can only reduce the error.
        directionError = 2*sin(courseRadius/2);
        normalAccelerationError = components(3)+domain.accelerationNormBound*directionError;
        yawRateRadius = min(yawRateRadius, ...
            (normalAccelerationError+domain.yawRateMaximum*components(2))/speed);
        sineError = (domain.rearAxleDistance*yawRateRadius+sin(domain.sideslipMaximum)*components(2))/speed;
        sideslipRadius = min(sideslipRadius,sineError/cos(domain.sideslipMaximum));
    end
    yawRadius = min(pi, bound.yaw+courseRadius+sideslipRadius);
    values = [repmat(positionRadius, 2, 1); repmat(velocityRadius, 2, 1); ...
        repmat(accelerationRadius, 2, 1); yawRadius; yawRateRadius];
    historyAvailable = true;
    if isfield(bound,"targetHistory")
        history = nrmmTargetHistory("enclose",bound.targetHistory,output.stateTime);
        if history.samples > 0
            historyAvailable = history.available;
            center = [target.targetPositionInertial;target.targetVelocityInertial;target.targetAccelerationInertial];
            historyRadius = max(abs([history.lower-center,history.upper-center]),[],2);
            values(1:6) = min(values(1:6),historyRadius);
            velocityBall = norm(values(3:4));
            if velocityBall < norm(target.targetVelocityInertial)
                values(7) = min(values(7),asin(velocityBall/norm(target.targetVelocityInertial)) ...
                    +domain.sideslipMaximum+abs(target.targetSideslip));
            end
            if history.heading.available
                difference = abs(atan2(sin(history.heading.center-target.targetHeadingInertial), ...
                    cos(history.heading.center-target.targetHeadingInertial)));
                historyAvailable = historyAvailable && difference<=values(7)+history.heading.radius;
                values(7) = min(values(7),difference+history.heading.radius);
            end
            output.targetEstimate.measurementHistoryEnclosure = history;
        end
    end
    available = egoAvailable && bound.valid && all(isfinite(values));
    available = available && historyAvailable;
    if ~available
        values(:) = inf;
    end
    output.targetEstimate.controllerErrorBound = localCertificate( ...
        "target-state-v1", output.stateTime, values, available, bound.scope);
    output.targetEstimate.controllerErrorBoundSource = "nrmm-state-time-enclosure";
    output.targetEstimate.targetPositionInertialErrorBound = values(1:2);
    output.targetEstimate.targetVelocityInertialErrorBound = values(3:4);
    output.targetEstimate.targetAccelerationInertialErrorBound = values(5:6);
    output.targetEstimate.targetYawErrorBound = values(7);
    output.targetEstimate.targetYawRateErrorBound = values(8);
    % This legacy contract field bounds |a| = hypot(A, V*omega), not A.
    % The prediction set below supplies the constant-parameter intervals.
    output.targetEstimate.predictionMotion = [];
    if design.target.modelJerkMaximum == 0
        % Every member has constant A and beta. Parameter uncertainty does
        % not introduce time-varying target maneuvers or future process noise.
        output.targetEstimate.predictionMotion = struct( ...
            "kind","nrmm-motion-v1", ...
            "curvatureMaximum",sin(domain.sideslipMaximum)/domain.rearAxleDistance, ...
            "speedRateMaximum",domain.scalarAccelerationMaximum, ...
            "scalarAccelerationMaximum",domain.accelerationNormBound);
        parameters = localTargetParameterBounds(target.targetVelocity, ...
            target.targetAcceleration, components(2), components(3), bound.yaw);
        % The inverse reconstruction clips A. Recenter its enclosure at the
        % value actually published to the controller, not the raw projection.
        rawAcceleration = 0;
        if speed > 0
            rawAcceleration = dot(target.targetVelocity,target.targetAcceleration)/speed;
        end
        parameters.speedRateErrorBound = parameters.speedRateErrorBound ...
            + abs(rawAcceleration-target.targetScalarAcceleration);
        relativeCourseRadius = pi;
        if components(2)<speed,relativeCourseRadius=asin(components(2)/speed);end
        if isfield(output.targetEstimate,'measurementHistoryEnclosure') && available
            % The history and observer enclose the same current state. Use
            % their intersection for prediction as well as publication.
            historyParameters = localTargetParameterBounds( ...
                target.targetVelocityInertial,target.targetAccelerationInertial, ...
                norm(values(3:4)),norm(values(5:6)),0);
            historyParameters.speedRateErrorBound = historyParameters.speedRateErrorBound ...
                +abs(rawAcceleration-target.targetScalarAcceleration);
            parameters.speedErrorBound = min(parameters.speedErrorBound,historyParameters.speedErrorBound);
            parameters.speedRateErrorBound = min(parameters.speedRateErrorBound,historyParameters.speedRateErrorBound);
            parameters.courseErrorBound = min(parameters.courseErrorBound,historyParameters.courseErrorBound);
            parameters.curvatureInterval = [max(parameters.curvatureInterval(1),historyParameters.curvatureInterval(1)); ...
                min(parameters.curvatureInterval(2),historyParameters.curvatureInterval(2))];
            historyCourse = min(historyParameters.courseErrorBound,values(7)+sideslipRadius);
            % Convert an inertial course enclosure to the uncertain ego
            % frame. Omitting ego yaw here would understate relative error.
            relativeCourseRadius = min(relativeCourseRadius,historyCourse+bound.yaw);
        end
        output.targetEstimate.predictionErrorSet = localPredictionSet( ...
            output,target,components,parameters,domain,available,relativeCourseRadius);
        if available && isfield(bound,'targetHistory')
            family=output.targetEstimate.predictionErrorSet;
            speedHistory=nrmmTargetHistory('speed',bound.targetHistory,output.stateTime,domain.scalarAccelerationMaximum);
            family.speedInterval=[max(family.speedInterval(1),speedHistory(1)); ...
                min(family.speedInterval(2),speedHistory(2))];
            family.available=family.available && family.speedInterval(1)<=family.speedInterval(2);
            family.historySpeedInterval=speedHistory;
            course=atan2(target.targetVelocityInertial(2),target.targetVelocityInertial(1));
            courseRadius=min(pi,family.courseRadius+bound.yaw);
            intervals=[family.speedInterval,family.accelerationInterval,family.curvatureInterval, ...
                course+[-1;1]*courseRadius];
            if family.available
                refined=nrmmTargetHistory('contractMotion',bound.targetHistory,output.stateTime,intervals);
            else
                refined=struct('intervals',intervals,'available',false,'checks',0,'usedSamples',0);
            end
            family.available=family.available && refined.available;
            if refined.available
                family.speedInterval=refined.intervals(:,1);
                family.accelerationInterval=refined.intervals(:,2);
                family.curvatureInterval=refined.intervals(:,3);
                family.courseRadius=min(family.courseRadius, ...
                    max(abs(refined.intervals(:,4)-course))+bound.yaw);
            end
            family.historyContraction=refined;
            % A controller with a tighter joint ego-pose posterior may
            % condition the same bounded radar/gyro history again. Retain
            % sensor records, rather than only the standalone heading hull.
            family.measurementHistory=bound.targetHistory;
            output.targetEstimate.predictionErrorSet=family;
        end
        if ~available
            parameters = struct("speedErrorBound", Inf, "courseErrorBound", Inf, ...
                "speedRateErrorBound", Inf, "curvatureInterval", [-Inf; Inf]);
        end
        output.targetEstimate.targetSpeedErrorBound = parameters.speedErrorBound;
        output.targetEstimate.targetCourseErrorBound = parameters.courseErrorBound;
        output.targetEstimate.targetSpeedRateErrorBound = parameters.speedRateErrorBound;
        output.targetEstimate.targetCurvatureInterval = parameters.curvatureInterval;
    end
end

function set = localPredictionSet(output,target,components,parameters,domain,available,courseRadius)
    curvatureLimit = sin(domain.sideslipMaximum)/domain.rearAxleDistance;
    speed = norm(target.targetVelocity);
    speedInterval = [max(domain.speedMinimum,speed-parameters.speedErrorBound); ...
        min(domain.speedMaximum,speed+parameters.speedErrorBound)];
    accelerationInterval = [max(-domain.scalarAccelerationMaximum, ...
        target.targetScalarAcceleration-parameters.speedRateErrorBound); ...
        min(domain.scalarAccelerationMaximum, ...
        target.targetScalarAcceleration+parameters.speedRateErrorBound)];
    curvatureInterval = [max(-curvatureLimit,parameters.curvatureInterval(1)); ...
        min(curvatureLimit,parameters.curvatureInterval(2))];
    yaw = NaN;
    if isfield(output,'egoYaw'),yaw = output.egoYaw;end
    intervals = [speedInterval,accelerationInterval,curvatureInterval];
    available = available && isfinite(yaw) && all(isfinite(intervals),'all') ...
        && all(intervals(1,:) <= intervals(2,:));
    set = struct('kind',"nrmm-constant-parameter-set-v1",'time',output.stateTime, ...
        'available',available,'referenceEgoPose',[output.egoPositionInertial;yaw], ...
        'relativePosition',target.relativePosition,'positionRadius',components(1), ...
        'courseCenter',atan2(target.targetVelocity(2),target.targetVelocity(1)), ...
        'courseRadius',courseRadius,'speedInterval',speedInterval, ...
        'accelerationInterval',accelerationInterval,'curvatureInterval',curvatureInterval, ...
        'rearAxleDistance',domain.rearAxleDistance, ...
        'scope',"currentObserverEnclosureWithConstantParameters", ...
        'futureMeasurementsAssumed',false);
end

function radius = localVelocityBounds(output, bound, input, design, age)
    radius = repmat(bound.bodyVelocity, 2, 1);
    if ~bound.orientationSet.valid || ~isfield(output, "egoBodyVelocity") ...
            || ~isfield(input, "gnssVelocity")
        return;
    end
    noise = design.sensors.velocityNoiseMaximum;
    if age > 0
        if ~isfield(bound.holdBounds, "acceleration") ...
                || ~isfinite(bound.holdBounds.acceleration)
            return;
        end
        noise = noise+bound.holdBounds.acceleration*age;
    end
    % Rotate the timestamped GNSS velocity ball over the certified yaw set.
    % Keep the observer point unchanged. Taking extrema before boxing retains
    % the small longitudinal error near straight travel; a norm radius copied
    % to both body components discards this directional information.
    velocity = input.gnssVelocity(:);
    coefficients = [velocity(1), velocity(2); velocity(2), -velocity(1)];
    intervals = bound.orientationSet.intervals;
    for component = 1:2
        cosine = coefficients(component, 1);
        sine = coefficients(component, 2);
        phase = atan2(sine, cosine);
        stationary = phase+(-2:3)*pi;
        inside = any(stationary >= intervals(:, 1) & stationary <= intervals(:, 2), 1);
        angles = [intervals(:); stationary(inside).'];
        values = cosine*cos(angles)+sine*sin(angles);
        padding = noise+64*eps(max(1, norm(velocity)));
        lower = min(values)-padding;
        upper = max(values)+padding;
        radius(component) = min(radius(component), ...
            max(abs([lower, upper]-output.egoBodyVelocity(component))));
    end
end

function certificate = localCertificate(kind, time, values, available, scope)
    certificate = struct("kind", kind, "time", time, "bounds", values, ...
        "available", available, "source", "nrmm-state-time-enclosure", ...
        "scope", scope, "futurePredictionIncluded", false, ...
        "floatingPointVerified", false);
end

%% NRMM parameter error bounds of a target estimate

function bounds = localTargetParameterBounds(velocity, acceleration, ...
        velocityRadius, accelerationRadius, frameRotationRadius)
    arguments
        velocity (2,1) double {mustBeReal,mustBeFinite}
        acceleration (2,1) double {mustBeReal,mustBeFinite}
        velocityRadius (1,1) double {mustBeReal,mustBeNonnegative}
        accelerationRadius (1,1) double {mustBeReal,mustBeNonnegative}
        frameRotationRadius (1,1) double {mustBeReal,mustBeNonnegative}
    end
    speed = norm(velocity);
    theta = pi;
    if velocityRadius < speed
        theta = asin(velocityRadius/speed);
    end
    componentRadius = accelerationRadius+2*norm(acceleration)*sin(theta/2);
    curvatureInterval = [-Inf; Inf];
    if velocityRadius < speed
        normalAcceleration = (velocity(1)*acceleration(2)-velocity(2)*acceleration(1))/speed;
        numerator = normalAcceleration+[-componentRadius; componentRadius];
        denominator = [(speed-velocityRadius)^2, (speed+velocityRadius)^2];
        quotients = numerator./denominator;
        curvatureInterval = [min(quotients, [], "all"); max(quotients, [], "all")];
    end
    bounds = struct("speedErrorBound", velocityRadius, ...
        "courseErrorBound", min(pi, frameRotationRadius+theta), ...
        "speedRateErrorBound", componentRadius, ...
        "curvatureInterval", curvatureInterval);
end
