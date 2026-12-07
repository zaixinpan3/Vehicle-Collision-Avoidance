function value = nrmmControllerErrorBounds(action, varargin)
%nrmmControllerErrorBounds Publish state-time enclosures for control.
%
%   output = nrmmControllerErrorBounds("publish", output, bound, input, design)
%       The comparison state bounds yaw, body velocity and [rho; q; s]. Absolute
%       position also uses the timestamped GNSS ball and the true speed domain.
%       These are current estimation bounds, not a prediction-horizon certificate.
%   observation = nrmmControllerErrorBounds("footprintObservation", track, root, limits, domain)
%       Publish current speed, course, body heading and position disk.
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

    switch string(action)
        case "publish"
            value = localPublish(varargin{:});
        case "egoBounds"
            value=localEgoBounds(varargin{:});
        case "footprintObservation"
            value = localFootprintObservation(varargin{:});
        case "targetParameters"
            value = localTargetParameterBounds(varargin{:});
        otherwise
            error("nrmmControllerErrorBounds:invalidAction", ...
                "Unknown NRMM controller-bound operation.");
    end
end

function obs=localFootprintObservation(track,root,limits,domain)
    speed=root(4);
    obs=struct('speed',[speed;speed],'headingRadius',0,'courseOffsets',limits(:,2),'current',[],'radius',0);
    if isfield(track,'positionDisk') && numel(track.positionDisk)==3 && all(isfinite(track.positionDisk))
        obs.current=track.positionDisk(1:2);obs.radius=track.positionDisk(3);
    end
    if isfield(track,'errorBound') && ~isempty(track.errorBound)
        radius=track.errorBound(1).targetComponents(2);
        if isfield(track,'state')
            velocity=track.state(3:4);speed=norm(velocity);
            course=atan2(velocity(2),velocity(1));
            halfWidth=pi;
            if speed>radius,halfWidth=asin(min(1,radius/speed));end
            referenceCourse=root(3)+mean(limits(:,2));
            arc=localIntersectCourse([-pi;pi],course-referenceCourse,halfWidth);
            if isfield(track,'generators') && isfield(track,'center')
                v=track.center(:,2);r=sum(abs(track.generators(2,:)));
                if norm(v)>r
                    arc=localIntersectCourse(arc,atan2(v(2),v(1))-referenceCourse,asin(r/norm(v)));
                end
            end
            if isfield(track,'velocityDisk')
                v=track.velocityDisk(1:2);r=track.velocityDisk(3);
                if norm(v)>r
                    arc=localIntersectCourse(arc,atan2(v(2),v(1))-referenceCourse,asin(r/norm(v)));
                end
            end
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
                    arc=localIntersectCourse(arc,center-referenceCourse,width);
                end
            else
                vRange=[0;Inf];
            end
            obs.speed=[max([0,speed-radius,vRange(1)]);min([track.speedUpper,speed+radius,vRange(2)])];
            if isfield(track,'courseArc')
                arc=localIntersectCourse(arc,track.courseArc(1)-referenceCourse,track.courseArc(2));
            end
            obs.headingRadius=min(pi,max(abs(arc))+diff(limits(:,2))/2);
            if isfield(track,'lastReturnHeading') && isfinite(track.lastReturnHeading) && track.lastReturn==track.time
                obs.headingRadius=min(obs.headingRadius,abs(angle(exp(1i*(track.lastReturnHeading-root(3))))));
            end
            % Keep the direct course constraint when body heading and slip
            % have been projected separately from the same velocity disk.
            obs.courseOffsets=[max(limits(1,2)-obs.headingRadius,mean(limits(:,2))+arc(1)); ...
                min(limits(2,2)+obs.headingRadius,mean(limits(:,2))+arc(2))];
        else
            obs.speed=[max(0,speed-radius);min(track.speedUpper,speed+radius)];
        end
    end
end

function arc=localIntersectCourse(prior,center,halfWidth)
    % Intersect angular observations before taking a real interval hull in
    % the reference frame. Both sides of the angle cut represent the same ray.
    arc=prior;
    if halfWidth>=pi,return;end
    center=atan2(sin(center),cos(center))+2*pi*(-1:1);
    guard=32*eps(pi);
    low=max(prior(1),center-halfWidth-guard);high=min(prior(2),center+halfWidth+guard);
    valid=low<=high;
    if any(valid),arc=[min(low(valid));max(high(valid))];end
end

function output = localPublish(output, bound, input, design, publishGenerator)
    if nargin<5,publishGenerator=true;end

    if isfield(input,"velocityErrorMaximum")
        design.sensors.velocityNoiseMaximum=input.velocityErrorMaximum;
    end
    age = max(0.0, output.stateTime-input.time);
    [egoBounds,egoAvailable,egoPosition,egoYawRate,exactInitial,bound]=localEgoBounds(output,bound,input,design,age);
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
    if publishGenerator && egoAvailable && isfield(output,'egoYaw') && isfield(output,'egoBodyVelocity') ...
            && isfield(input,'gnssVelocity')
        noise=design.sensors.velocityNoiseMaximum;
        if age>0,noise=noise+bound.holdBounds.acceleration*age;end
        if isfinite(noise)
            angle=output.egoYaw;rotation=[cos(angle),sin(angle);-sin(angle),cos(angle)];
            velocity=rotation*input.gnssVelocity(:);
            remainder=norm(velocity)*bound.yaw^2/2;
            offset=abs(velocity-output.egoBodyVelocity(:))+remainder;
            if exactInitial,offset(:)=0;end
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
    if isfield(target,'intrinsicCourseRadius')
        courseRadius=min(courseRadius,target.intrinsicCourseRadius);
    end
    yawRateRadius = domain.yawRateMaximum+abs(target.targetYawRate);
    sideslipRadius = domain.sideslipMaximum+abs(target.targetSideslip);
    if isfield(target,'intrinsicBounds')
        k=target.intrinsicBounds(:,3);beta=asin(max(-1,min(1,domain.rearAxleDistance*k)));
        sideslipRadius=max(abs(beta-target.targetSideslip));
        rates=jordanMomentConsistency.product(target.intrinsicBounds(:,1),k);
        yawRateRadius=min(yawRateRadius,max(abs(rates-target.targetYawRate)));
    elseif components(2) < speed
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
    available = egoAvailable && bound.valid && all(isfinite(values));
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
        parameterAvailable=available;
        if isfield(target,'intrinsicBounds')
            parameterAvailable=egoAvailable && bound.valid && isfinite(components(1)) && isfinite(courseRadius);
            box=target.intrinsicBounds;
            parameters=struct('speedErrorBound',max(abs(box(:,1)-speed)), ...
                'courseErrorBound',min(pi,bound.yaw+courseRadius), ...
                'speedRateErrorBound',max(abs(box(:,2)-target.targetScalarAcceleration)), ...
                'curvatureInterval',box(:,3));
        else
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
        end
        output.targetEstimate.predictionErrorSet = localPredictionSet( ...
            output,target,components,parameters,domain,parameterAvailable,courseRadius);
        if ~parameterAvailable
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
    curvatureInterval = [max(-curvatureLimit,parameters.curvatureInterval(1)); ...
        min(curvatureLimit,parameters.curvatureInterval(2))];
    if isfield(target,'intrinsicBounds')
        speedInterval=target.intrinsicBounds(:,1);
        accelerationInterval=target.intrinsicBounds(:,2);
    else
        speed = norm(target.targetVelocity);
        speedInterval = [max(domain.speedMinimum,speed-parameters.speedErrorBound); ...
            min(domain.speedMaximum,speed+parameters.speedErrorBound)];
        accelerationInterval = [max(-domain.scalarAccelerationMaximum, ...
            target.targetScalarAcceleration-parameters.speedRateErrorBound); ...
            min(domain.scalarAccelerationMaximum, ...
            target.targetScalarAcceleration+parameters.speedRateErrorBound)];
    end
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

function [egoBounds,egoAvailable,egoPosition,egoYawRate,exactInitial,bound]=localEgoBounds(output,bound,input,design,age)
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
    if age==0 && isfield(output,'egoBodyVelocity') && isfield(input,'courseGeometry') ...
            && isfield(input.courseGeometry,'lateralMeasurement')
        lateral=input.courseGeometry.lateralMeasurement;
        if lateral.consistent && all(isfinite([lateral.lower,lateral.upper]))
            velocityBounds(2)=min(velocityBounds(2), ...
                max(abs([lateral.lower,lateral.upper]-output.egoBodyVelocity(2))));
        end
    end
    exactInitial=age==0 && isfield(input,'exactInitialEgo') && input.exactInitialEgo;
    if exactInitial
        egoPosition=0;egoYawRate=0;bound.yaw=0;bound.bodyVelocity=0;velocityBounds(:)=0;
    end
    egoBounds = [egoPosition; egoPosition; bound.yaw; velocityBounds; egoYawRate];
    egoAvailable = bound.egoValid && bound.orientationSet.valid && all(isfinite(egoBounds));
    if ~egoAvailable
        egoBounds(:) = inf;
    end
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
