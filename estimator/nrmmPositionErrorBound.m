function bound = nrmmPositionErrorBound(action, varargin)
% nrmmPositionErrorBound Maintain a deterministic sampled position enclosure.
% initialize(design,cfg,state,time,prior), measure(bound,input,state),
% advance(bound,input,before,after,firstDerivative,h), reset(bound,state).
% inertialTarget(bound,states,firstDerivatives,detected,radarRadius,h,design)
% applies the same target comparison to the compact inertial-frame observer.
% State fields: yaw, bodyVelocity, targetState (6-by-1), radarPredictor (2-by-1).
% Yaw centers the optional initial prior. Subsequent yaw bounds enclose the
% propagated/intersected orientation set about the actual numerical yaw estimate.
% Prior, when supplied, declares true initial error norm bounds in fields yaw,
% bodyVelocity and targetComponents (3-by-1). Otherwise use the physical domain.
% The enclosure concerns the actual accepted numerical states. Linear-path
% defects account for integration error, and predictor error is an additional
% comparison state. Guarantees are conditional on declared true motion/sensor
% bounds, in real arithmetic; floating-point guards are not interval arithmetic.

    switch string(action)
        case "initialize"
            bound = localInitialize(varargin{:});
        case "measure"
            bound = localMeasure(varargin{:});
        case "inertialTarget"
            bound=localInertialTarget(varargin{:});
        case "egoInterval"
            bound=localEgoInterval(varargin{:});
        case "advance"
            bound = localAdvance(varargin{:});
        case "reset"
            bound = localReset(varargin{:});
        otherwise
            error("nrmmPositionErrorBound:unknownAction", "Unknown bound action.");
    end
end

function bound = localInitialize(design,cfg,state,time,prior)
    if nargin < 5
        prior = struct();
    end
    initialYaw = 0.0;
    if isfield(state,"yaw")
        initialYaw = state.yaw;
    end
    holdBounds = struct( ...
        "acceleration",localHoldBound(cfg,"accelerationNormMaximum"), ...
        "bodyAccelerationRate",localHoldBound(cfg,"bodyAccelerationRateMaximum"), ...
        "yawAcceleration",localHoldBound(cfg,"yawAccelerationMaximum"));
    bound = struct("design",design,"holdBounds",holdBounds,"time",time, ...
        "yaw",pi,"bodyVelocity",design.operatingDomain.egoSpeedMaximum+norm(state.bodyVelocity), ...
        "targetComponents",zeros(3,1),"targetLyapunov",0, ...
        "radarPredictor",0, ...
        "trueRangeMaximum",design.target.domain.relativePositionMaximum, ...
        "egoValid",true,"valid",true,"reason","declared-domain-prior", ...
        "lastRadarTime",NaN, ...
        "orientationSet",nrmmSet.yaw("initialize",initialYaw,pi), ...
        "lastDefect",struct(),"lastComparison",struct([]), ...
        "integrationErrorIncluded",true,"floatingPointVerified",false, ...
        "scope","conditional deterministic containment; no sampled exponential stability claim");
    bound = localReset(bound,state);
    if ~isempty(fieldnames(prior))
        validateattributes(prior.yaw,{'double'},{'real','scalar','finite','>=',0,'<=',pi});
        validateattributes(prior.bodyVelocity,{'double'},{'real','scalar','finite','nonnegative'});
        bound.yaw = min(bound.yaw,prior.yaw);
        bound.bodyVelocity = min(bound.bodyVelocity,prior.bodyVelocity);
        if isfield(prior,'targetComponents')
            validateattributes(prior.targetComponents,{'double'}, ...
                {'real','finite','nonnegative','size',[3,1]});
            bound.targetComponents = min(bound.targetComponents,prior.targetComponents);
            bound.targetLyapunov = localMetricBound( ...
                bound.targetComponents,design);
            bound.radarPredictor = bound.targetComponents(1) ...
                + norm(state.radarPredictor-state.targetState(1:2));
            bound.trueRangeMaximum = min(bound.trueRangeMaximum, ...
                norm(state.targetState(1:2))+bound.targetComponents(1));
        end
        bound.reason = "declared-initial-error-prior";
    end
    bound.orientationSet = nrmmSet.yaw("initialize",initialYaw,bound.yaw);
end

function bound = localReset(bound,state)
    domain = bound.design.target.domain;
    physical = state.targetState;
    bound.trueRangeMaximum = domain.relativePositionMaximum;
    bound.targetComponents = [domain.relativePositionMaximum; ...
        domain.speedMaximum;domain.accelerationNormBound] ...
        + [norm(physical(1:2));norm(physical(3:4));norm(physical(5:6))];
    bound.targetLyapunov = localMetricBound( ...
        bound.targetComponents,bound.design);
    bound.radarPredictor = domain.relativePositionMaximum ...
        + norm(state.radarPredictor);
    bound.valid = bound.egoValid;
    bound.reason = "declared-domain-prior";
    if ~bound.egoValid
        bound.reason = "ego-bound-invalid-reinitialize-runtime";
    end
    bound.lastRadarTime = NaN;

end

function bound = localMeasure(bound,input,state)
    if abs(bound.time-input.time) > 128*eps(max(1,abs(input.time)))
        error("nrmmPositionErrorBound:measurementTimeMismatch", ...
            "The measurement and current bound must have the same timestamp.");
    end
    design = bound.design;
    if isfield(input,"velocityErrorMaximum")
        design.sensors.velocityNoiseMaximum=input.velocityErrorMaximum;
    end
    sensors = design.sensors;
    domain = design.operatingDomain;
    % The runtime supplies the course geometry it integrates with; it holds
    % the certified lateral measurement (force balance or kinematic).
    if isfield(input,"courseGeometry")
        course = input.courseGeometry;
    else
        course = nrmmEgoCourseGeometry("course",input,design);
    end
    lateral = course.lateralMeasurement;
    center = NaN;
    if lateral.source=="force-balance",center = lateral.center;end
    velocityMeasurement = nrmmObserverVectorField("velocityMeasurement", ...
        input.gnssVelocity,input.yawRate,design,center);
    sensorConsistent = lateral.consistent ...
        && abs(input.yawRate) <= localGuard(domain.egoYawRateMaximum+sensors.gyroscopeNoiseMaximum) ...
        && norm(input.bodyAcceleration) <= localGuard(bound.holdBounds.acceleration+sensors.accelerometerNoiseMaximum);
    if ~sensorConsistent
        bound.egoValid = false;
        bound.valid = false;
        bound.reason = "ego-measurement-inconsistent-with-declared-bounds";
    end
    % A failed yaw intersection invalidates only orientation-based outputs.
    % An uninformative correspondence contributes S^1 and never a false center.
    measurementSet = nrmmSet.yaw("initialize",course.correspondence.heading, ...
        course.correspondence.radius);
    if ~sensorConsistent
        measurementSet.intervals = zeros(0,2);
    end
    bound.orientationSet = nrmmSet.yaw("intersect",bound.orientationSet,measurementSet);
    bound.yaw = nrmmSet.yaw("radiusAbout",bound.orientationSet,state.yaw);
    model = design.yaw.courseModel;
    % ||y_v - v|| <= (epsG + rho)/cos(b), with rho the certified lateral
    % radius: l*(epsW + dSt) for the kinematic relation, the force-balance
    % interval half-width otherwise. Used for initial/measurement containment;
    % propagation below combines the common gyro column first.
    velocityNoise = localSpeedReconstructionBound(sensors.velocityNoiseMaximum+lateral.radius, ...
        model.sideslipDomainMaximum,norm(velocityMeasurement),domain.egoSpeedMaximum);
    bound.heldVelocityNorm=norm(velocityMeasurement);
    bound.velocityMeasurementNoise = velocityNoise;
    bound.lateralMeasurementRadius = lateral.radius;
    bound.velocityMeasurementSource = string(lateral.source);
    residual = norm(velocityMeasurement-state.bodyVelocity);
    if residual > localGuard(bound.bodyVelocity+velocityNoise)
        bound.egoValid = false;
        bound.valid = false;
        bound.reason = "velocity-measurement-inconsistent-with-declared-bounds";
    end
    bound.bodyVelocity = min(bound.bodyVelocity,localGuard(residual+velocityNoise));
    if input.radarDetectionAvailable
        position = input.radarRelativePosition(:);
        residual = norm(position-state.targetState(1:2));
        if residual > localGuard(bound.targetComponents(1)+sensors.radarNoiseMaximum) ...
                || norm(position) > localGuard(bound.trueRangeMaximum+sensors.radarNoiseMaximum)
            bound.valid = false;
            bound.reason = "radar-measurement-inconsistent-with-prior";
        end
        bound.targetComponents(1) = min(bound.targetComponents(1), ...
            localGuard(residual+sensors.radarNoiseMaximum));
        bound.radarPredictor = localGuard(sensors.radarNoiseMaximum);
        bound.trueRangeMaximum = min(bound.trueRangeMaximum, ...
            localGuard(norm(position)+sensors.radarNoiseMaximum));
        bound.lastRadarTime = input.time;
        bound.targetLyapunov = min(bound.targetLyapunov, ...
            localMetricBound(bound.targetComponents,design));
    end
end

function bound=localEgoInterval(bound,input,states,first,step)
    % In the force-balance observer the ego row of the comparison system
    % is scalar and independent of all target rows. Propagate that row on
    % the original RK mesh. The separate radar observer owns the target.
    design=bound.design;domain=design.operatingDomain;sensors=design.sensors;
    k=design.velocity.gain;v=states(1:2,:);d=diff(v,1,2);
    drift=-input.yawRate*[-d(2,:);d(1,:)]-k*d;
    defects=localGuard(vecnorm(d/step-first(1:2,:)-drift/2)+vecnorm(drift)/2);
    age=max(0,bound.time-input.time)+(1:size(d,2))*step;
    gyro=min(domain.egoYawRateMaximum+abs(input.yawRate), ...
        sensors.gyroscopeNoiseMaximum+bound.holdBounds.yawAcceleration*age);
    A=bound.holdBounds.acceleration;am=norm(input.bodyAcceleration);
    envelope=min(A,am+sensors.accelerometerNoiseMaximum+bound.holdBounds.bodyAccelerationRate*age);
    ae=min(A+am,sensors.accelerometerNoiseMaximum+bound.holdBounds.bodyAccelerationRate*age);
    measured=norm(input.gnssVelocity);
    ve=min(domain.egoSpeedMaximum+measured,input.velocityErrorMaximum+envelope.*age);
    lateral=(envelope+(abs(input.yawRate)+gyro).*min(domain.egoSpeedMaximum,measured+ve)).*age;
    noise=localSpeedReconstructionBound(ve+bound.lateralMeasurementRadius+lateral, ...
        design.yaw.courseModel.sideslipDomainMaximum,bound.heldVelocityNorm,domain.egoSpeedMaximum);
    forcing=ae+gyro*domain.egoSpeedMaximum+k*noise+defects;
    decay=exp(-k*step);mass=-expm1(-k*step)/k;
    caps=localGuard(domain.egoSpeedMaximum+vecnorm(v(:,2:end)));
    for j=1:numel(age)
        bound.bodyVelocity=min(caps(j),localGuard(decay*bound.bodyVelocity+mass*forcing(j)));
    end
    bound.orientationSet=nrmmSet.yaw("propagate",bound.orientationSet, ...
        input.yawRate*step*numel(age),sum(gyro)*step);
    bound.yaw=nrmmSet.yaw("radiusAbout",bound.orientationSet,states(end,end));
    bound.time=bound.time+step*numel(age);
    bound.lastGyroscopeHoldError=gyro(end);bound.usesAccelerationEnvelope=true;
    bound.valid=false;bound.reason="ego-only-interval";
end

function bound = localAdvance(bound,input,before,after,first,step)
    validateattributes(step,{'double'},{'scalar','real','finite','positive'});
    design = bound.design;
    if isfield(input,"velocityErrorMaximum")
        design.sensors.velocityNoiseMaximum=input.velocityErrorMaximum;
    end
    target = design.target;
    domain = design.operatingDomain;
    age = max(0,bound.time-input.time)+step;
    gyroError = domain.egoYawRateMaximum+abs(input.yawRate);
    if isfinite(bound.holdBounds.yawAcceleration)
        gyroError = min(gyroError,design.sensors.gyroscopeNoiseMaximum ...
            + bound.holdBounds.yawAcceleration*age);
    end
    defect = localDefect(before,after,first,input,design,step);
    velocityCap = domain.egoSpeedMaximum ...
        + max(norm(before.bodyVelocity),norm(after.bodyVelocity));
    bound.orientationSet = nrmmSet.yaw("propagate",bound.orientationSet, ...
        input.yawRate*step,gyroError*step);
    egoMatrix = 0;
    egoInput = 0;
    egoInitial = bound.bodyVelocity;
    accelerationEnvelope = bound.holdBounds.acceleration;
    if isfinite(bound.holdBounds.bodyAccelerationRate)
        accelerationEnvelope = min(accelerationEnvelope,norm(input.bodyAcceleration) ...
            + design.sensors.accelerometerNoiseMaximum+bound.holdBounds.bodyAccelerationRate*age);
    end
    if isfinite(accelerationEnvelope)
        accelerationError = bound.holdBounds.acceleration+norm(input.bodyAcceleration);
        if isfinite(bound.holdBounds.bodyAccelerationRate)
            accelerationError = min(accelerationError,design.sensors.accelerometerNoiseMaximum ...
                + bound.holdBounds.bodyAccelerationRate*age);
        end
        velocityError = min(domain.egoSpeedMaximum+norm(input.gnssVelocity), ...
            design.sensors.velocityNoiseMaximum+accelerationEnvelope*age);
        effectiveSensors = design.sensors;
        effectiveSensors.velocityNoiseMaximum = velocityError;
        effectiveSensors.gyroscopeNoiseMaximum = gyroError;
        effectiveSensors.accelerometerNoiseMaximum = accelerationError;
        egoMatrix = -design.velocity.gain;
        if isfield(bound,"velocityMeasurementSource") && bound.velocityMeasurementSource=="force-balance"
            % e' = -k e - u J e + (a_m - a) - (u - r) J v + k (y - v(t)), with
            % the measurement y held from the sample. ||y - v(t)|| <= (dS + dW)
            % / cos(b): the speed error dS = velocityError (GNSS noise plus the
            % speed change over the age) and the lateral error dW = the
            % certified radius at the sample plus the change of v_y since
            % then, |v_y'| = |a_y - r v_x| <= ||a|| + |r| ||v||.
            rateBound = abs(input.yawRate)+gyroError;
            speedBound = min(domain.egoSpeedMaximum,norm(input.gnssVelocity)+velocityError);
            lateralDrift = (accelerationEnvelope+rateBound*speedBound)*age;
            heldNorm=Inf;
            if isfield(bound,'heldVelocityNorm'),heldNorm=bound.heldVelocityNorm;end
            measurementNoise = localSpeedReconstructionBound(velocityError+bound.lateralMeasurementRadius+lateralDrift, ...
                design.yaw.courseModel.sideslipDomainMaximum,heldNorm,domain.egoSpeedMaximum);
            egoInput = accelerationError+gyroError*domain.egoSpeedMaximum ...
                +design.velocity.gain*measurementNoise+defect.bodyVelocity;
        else
            velocityCertificate = nrmmObserverCertificate("velocity",design.velocity.gain, ...
                [domain.egoSpeedMinimum,domain.egoSpeedMaximum], ...
                design.yaw.courseModel,effectiveSensors);
            egoInput = velocityCertificate.disturbanceBound+defect.bodyVelocity;
        end
    else
        % A sample acceleration does not bound intersample acceleration.
        % The true speed domain still gives a finite uniform velocity error.
        egoInitial = localGuard(velocityCap);
    end
    velocityPathMaximum = velocityCap;
    if isfinite(accelerationEnvelope)
        equilibrium = egoInput/design.velocity.gain;
        velocityPathMaximum = min(velocityPathMaximum, ...
            localGuard(max(bound.bodyVelocity,equilibrium)));
    end
    range = bound.trueRangeMaximum ...
        + (domain.egoSpeedMaximum+target.domain.speedMaximum)*step;
    gyroCertificate = nrmmObserverCertificate("targetGyro", ...
        target.lyapunovMatrix,target.bandwidth,target.domain,range);
    gyroCoefficient = gyroCertificate.coefficient;
    [bound,next,comparison]=localTargetComparison(bound,input,before,after,step,design,defect, ...
        range,gyroCoefficient,gyroError,egoMatrix,egoInitial,egoInput,velocityPathMaximum);
    bound.yaw = nrmmSet.yaw("radiusAbout",bound.orientationSet,after.yaw);
    bound.bodyVelocity = min(next(1),localGuard(domain.egoSpeedMaximum+norm(after.bodyVelocity)));
    bound.time = bound.time+step;
    bound.lastDefect = defect;
    bound.lastComparison = comparison;
    bound.lastGyroscopeHoldError = gyroError;
    bound.usesAccelerationEnvelope = isfinite(accelerationEnvelope);
end

function [bound,next,comparison]=localTargetComparison(bound,input,before,after,step,design,defect, ...
        range,gyroCoefficient,gyroError,egoMatrix,egoInitial,egoInput,velocityPathMaximum)
    target=design.target;
    coder.varsize('matrix',[5,5],[true,true]);
    coder.varsize('forcing','initial','next',[5,1],[true,false]);
    if input.radarDetectionAvailable
        matrix = zeros(3);
        matrix(1,1) = egoMatrix;
        matrix(2,1:3) = [design.coupling.targetVelocityCoupling, ...
            -target.lambda,target.disturbanceCoefficients.radar];
        matrix(3,1:2) = [1,target.componentConversion(2)];
        forcing = [egoInput;gyroCoefficient*gyroError ...
            + target.disturbanceCoefficients.modelJerk*target.observerModelJerkMaximum ...
            + localMetricBound(defect.target,design); ...
            range*gyroError+defect.radarPredictor];
        initial = [egoInitial;bound.targetLyapunov;bound.radarPredictor];
        next = localComparisonStep(matrix,forcing,initial,step);
        bound.targetLyapunov = next(2);
        components = target.componentConversion*next(2);
        predictor = next(3);
        mode = "radar-correction";
    else
        % No negative target decay is claimed when radar correction is off.
        matrix = zeros(5);
        matrix(1,1) = egoMatrix;
        matrix(2,[1,3]) = 1;
        matrix(3,4) = 1;
        matrix(4,3:4) = [target.lipschitzCertificate.phiVelocity, ...
            target.lipschitzCertificate.phiAcceleration];
        matrix(5,[1,3]) = 1;
        forcing = [egoInput;gyroError*[range;target.domain.speedMaximum; ...
            target.domain.accelerationNormBound]+defect.target ...
            + [0;0;target.observerModelJerkMaximum];range*gyroError+defect.radarPredictor];
        initial = [egoInitial;bound.targetComponents;bound.radarPredictor];
        next = localComparisonStep(matrix,forcing,initial,step);
        components = next(2:4);
        predictor = next(5);
        bound.targetLyapunov = localMetricBound(components,design);
        mode = "radar-dropout";
    end
    % Independent domain enclosures can only tighten valid error bounds.
    qCap = target.domain.speedMaximum+max(norm(before.targetState(3:4)), ...
        norm(after.targetState(3:4)));
    predictorCap = bound.radarPredictor+step*(qCap+velocityPathMaximum ...
        + range*gyroError+defect.radarPredictor);
    predictor = min(predictor,localGuard(predictorCap));
    physical = after.targetState;
    caps = [range+norm(physical(1:2));target.domain.speedMaximum+norm(physical(3:4)); ...
        target.domain.accelerationNormBound+norm(physical(5:6))];
    components = min(components,localGuard(caps));
    components(1) = min(components(1), ...
        localGuard(predictor+norm(after.radarPredictor-physical(1:2))));
    bound.targetComponents = components;
    bound.targetLyapunov = min(bound.targetLyapunov, ...
        localMetricBound(components,design));
    bound.radarPredictor = predictor;
    bound.trueRangeMaximum = localGuard(range);
    if nargout>2
        comparison=struct("matrix",matrix,"input",forcing,"initial",initial, ...
            "final",next,"step",step,"mode",mode);
    end
end

function bound=localInertialTarget(prior,states,first,detected,radius,step,design,initialRadii)
    % Same sampled comparison in inertial axes. Each retained ego member
    % supplies its synchronized frame, so the ego and gyro terms vanish.
    x=states(7:12,1); domain=design.target.domain;
    if nargin>=8 && isempty(prior)
        components=localGuard(initialRadii);
        bound=struct('targetComponents',components,'targetLyapunov',0, ...
            'trueRangeMaximum',0,'radarPredictor',0);
        bound.targetLyapunov=localMetricBound(bound.targetComponents,design);
        bound.trueRangeMaximum=norm(x(1:2))+bound.targetComponents(1);
        bound.radarPredictor=bound.targetComponents(1);
    else
        bound=prior(1);
    end
    if detected
        bound.radarPredictor=radius;
        bound.targetComponents(1)=min(bound.targetComponents(1),norm(states(13:14,1)-x(1:2))+radius);
        bound.targetLyapunov=min(bound.targetLyapunov,localMetricBound(bound.targetComponents,design));
    else
        % The coast predictor starts at the estimated position.
        bound.radarPredictor=bound.targetComponents(1);
    end
    input=struct('radarDetectionAvailable',detected,'yawRate',0);
    if isempty(first),return;end
    % Substep defects depend only on the accepted RK states. Compute them
    % together; the bound and absorbing-stop update still run in time order.
    defects=localDefect(localInertialState(states(:,1:end-1)),localInertialState(states(:,2:end)), ...
        localInertialState(first),input,design,step);
    before=localInertialState(states(:,1));
    for i=1:size(first,2)
        after=localInertialState(states(:,i+1));
        defect=struct('target',defects.target(:,i),'radarPredictor',defects.radarPredictor(i));
        range=bound.trueRangeMaximum+domain.speedMaximum*step;
        stopSpeed=domain.scalarAccelerationMaximum*step;
        canStop=norm(before.targetState(3:4))<=bound.targetComponents(2)+stopSpeed;
        priorRadii=bound.targetComponents;
        speedUpper=norm(before.targetState(3:4))+priorRadii(2)+step*domain.accelerationNormBound;
        jerk=hypot(speedUpper*domain.yawRateMaximum^2,3*domain.scalarAccelerationMaximum*domain.yawRateMaximum);
        % Integrate the same error about the accepted observer states. This
        % retains component information lost by a scalar Lyapunov projection.
        delta=after.targetState-before.targetState;
        transport=[priorRadii(1)+norm(delta(1:2)-step*before.targetState(3:4))+ ...
            step*priorRadii(2)+step^2*domain.accelerationNormBound/2; ...
            priorRadii(2)+norm(delta(3:4)-step*before.targetState(5:6))+step*priorRadii(3)+step^2*jerk/2; ...
            priorRadii(3)+norm(delta(5:6))+step*jerk];
        bound=localTargetComparison(bound,input,before,after,step,design,defect,range,0,0,0,0,0,0);
        bound.targetComponents=min(bound.targetComponents,localGuard(transport));
        if canStop
            % A stop inside this substep resets true derivatives to zero.
            % Include that branch alongside the smooth NRMM comparison.
            stopped=[priorRadii(1)+stopSpeed*step+norm(after.targetState(1:2)-before.targetState(1:2)); ...
                norm(after.targetState(3:4));norm(after.targetState(5:6))];
            bound.targetComponents=max(bound.targetComponents,localGuard(stopped));
            bound.targetLyapunov=max(bound.targetLyapunov,localMetricBound(stopped,design));
            bound.radarPredictor=max(bound.radarPredictor,localGuard(stopped(1)+norm(after.radarPredictor-after.targetState(1:2))));
        end
        bound.targetLyapunov=min(bound.targetLyapunov,localMetricBound(bound.targetComponents,design));
        before=after;
    end
end

function state=localInertialState(packed)
    state=struct('bodyVelocity',zeros(2,size(packed,2)),'targetState',packed(7:12,:),'radarPredictor',packed(13:14,:));
end

function defect = localDefect(before,after,first,input,design,step)
% A posteriori defect of the line joining two accepted numerical states.
% Affine target rows use their exact midpoint variation. Only Phi needs a
% global Lipschitz remainder. No RK4 order or unbounded fifth derivative is used.
    cross = [0,-1;1,0];
    deltaVelocity = after.bodyVelocity-before.bodyVelocity;
    velocityDelta = -input.yawRate*cross*deltaVelocity ...
        -design.velocity.gain*deltaVelocity;
    defect = struct("bodyVelocity",localGuard( ...
        vecnorm(deltaVelocity/step-first.bodyVelocity-0.5*velocityDelta) ...
        + 0.5*vecnorm(velocityDelta)), ...
        "target",zeros(3,size(deltaVelocity,2)), ...
        "radarPredictor",zeros(1,size(deltaVelocity,2)));
    delta = after.targetState-before.targetState;
    deltaPredictor = after.radarPredictor-before.radarPredictor;
    gains = double(input.radarDetectionAvailable)*design.target.innovationGains;
    innovationDelta = deltaPredictor-delta(1:2,:);
    linearDelta = [delta(3:4,:)-deltaVelocity-input.yawRate*cross*delta(1:2,:) ...
        + gains(1)*innovationDelta;delta(5:6,:)-input.yawRate*cross*delta(3:4,:) ...
        + gains(2)*innovationDelta;-input.yawRate*cross*delta(5:6,:) ...
        + gains(3)*innovationDelta];
    residual = delta/step-first.targetState-0.5*linearDelta;
    for component = 1:3
        rows = (2*component-1):(2*component);
        defect.target(component,:) = vecnorm(residual(rows,:))+0.5*vecnorm(linearDelta(rows,:));
    end
    defect.target(3,:) = defect.target(3,:) ...
        + design.target.lipschitzCertificate.phiVelocity*vecnorm(delta(3:4,:)) ...
        + design.target.lipschitzCertificate.phiAcceleration*vecnorm(delta(5:6,:));
    predictorDelta = delta(3:4,:)-deltaVelocity-input.yawRate*cross*deltaPredictor;
    defect.radarPredictor = localGuard( ...
        vecnorm(deltaPredictor/step-first.radarPredictor-0.5*predictorDelta) ...
        + 0.5*vecnorm(predictorDelta));
    defect.target = localGuard(defect.target);
end

function next = localComparisonStep(matrix,forcing,initial,step)
% Cache the state/input flow, which is independent of the changing forcing.
% The augmented identity integrates constant inputs without inverting H.
    count = numel(initial);
    if ~coder.target('MATLAB')
        transition=expm(step*[matrix,eye(count);zeros(count,2*count)]);
        next=localGuard(max(0,transition(1:count,:)*[initial;forcing]));
        return
    end
    persistent cachedMatrices cachedSteps cachedFlows
    if isempty(cachedMatrices)
        cachedMatrices = cell(0,1);cachedSteps = zeros(0,1);cachedFlows = cell(0,1);
    end
    selected = [];
    for index = 1:numel(cachedSteps)
        if step==cachedSteps(index) && isequal(matrix,cachedMatrices{index})
            selected = index;break;
        end
    end
    if isempty(selected)
        transition = expm(step*[matrix,eye(count);zeros(count,2*count)]);
        flow = transition(1:count,:);
        if numel(cachedSteps)==4
            cachedMatrices(1) = [];cachedSteps(1) = [];cachedFlows(1) = [];
        end
        cachedMatrices{end+1,1} = matrix;cachedSteps(end+1,1) = step;cachedFlows{end+1,1} = flow;
    else
        flow = cachedFlows{selected};
    end
    next = localGuard(max(0,flow*[initial;forcing]));
end

function value = localMetricBound(components,design)
    scaled = [1;1/design.target.bandwidth;1/design.target.bandwidth^2].*components;
    value = localGuard(sqrt(scaled.'*abs(design.target.lyapunovMatrix)*scaled));
end

function value = localHoldBound(cfg,name)
    value = Inf;
    if isfield(cfg.ego.domain,name)
        value = cfg.ego.domain.(name);
    end
    validateattributes(value,{'double'},{'real','scalar','nonnegative','nonnan'});
end

function radius=localSpeedReconstructionBound(error,halfAngle,measuredNorm,speedLimit)
    % The inverse through longitudinal speed loses its finite slope at a
    % right angle. The measured point and the physical speed ball still give
    % a finite error radius there.
    if halfAngle<pi/2
        radius=error/cos(halfAngle);
    else
        radius=measuredNorm+speedLimit;
    end
end

function value = localGuard(value)
% A conservative engineering roundoff guard, not directed interval arithmetic.
    finite = isfinite(value);
    value(finite) = value(finite)+256*eps(max(1,abs(value(finite))));
    value(isnan(value)) = Inf;
end
