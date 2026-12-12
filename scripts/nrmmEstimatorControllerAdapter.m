function varargout = nrmmEstimatorControllerAdapter(action, varargin)
% nrmmEstimatorControllerAdapter Connect synthetic sensors to the NRMM.
%
% This adapter is intentionally one-way:
%   plant/target truth -> allowed synthetic sensors -> NRMM -> controller.
% Plant truth is used only to synthesize measurements and evaluate results.

    action = lower(string(action));
    switch action
        case "initialize"
            [varargout{1}, varargout{2}] = localInitialize(varargin{:});
        case "sample"
            [varargout{1}, varargout{2}, varargout{3}, ...
                varargout{4}, varargout{5}] = localSample(varargin{:});
        otherwise
            error("nrmmEstimatorControllerAdapter:invalidAction", ...
                "action must be 'initialize' or 'sample'.");
    end
end

function [context, initialization] = localInitialize( ...
        cfg, initialEgoTruth, targetStateFunction)
    localAddProjectPaths();
    localValidateConfiguration(cfg);
    if ~isa(targetStateFunction, "function_handle")
        error("nrmmEstimatorControllerAdapter:invalidTargetFunction", ...
            "targetStateFunction must be a function handle.");
    end

    samplePeriod = cfg.observer.runtime.samplePeriod;
    stream = RandStream("mt19937ar", Seed=cfg.randomSeed);
    [currentFrame, initialAudit] = localSensorFrame(cfg,stream,0,initialEgoTruth, ...
        localNominalBodyAcceleration(initialEgoTruth),targetStateFunction(0,initialEgoTruth));
    observerDesign = covariantHighGain.parameters(cfg.observer);
    % The initial position is observed. An unmeasured velocity starts at the
    % center of the physical speed disk and yaw has its full angular prior.
    egoInitial = struct('position',[currentFrame.xGps;currentFrame.yGps],'yaw',0, ...
        'bodyVelocity',zeros(2,1),'inertialVelocity',zeros(2,1), ...
        'inertialVelocityRadius',observerDesign.operatingDomain.egoSpeedMaximum);
    targetAcquired = currentFrame.radarDetectionAvailable;
    targetInitialState = zeros(6,1);
    if targetAcquired,targetInitialState(1:2)=currentFrame.radarRelativePosition(:);end
    options = struct( ...
        "initialTime", 0.0, ...
        "egoInitialPosition", egoInitial.position, ...
        "egoInitialYaw", egoInitial.yaw, ...
        "egoInitialBodyVelocity", egoInitial.bodyVelocity, ...
        "targetInitialState", targetInitialState, ...
        "targetIdentifier", "synthetic-radar-track-1", ...
        "inertialVelocityInitialization",struct("value",egoInitial.inertialVelocity, ...
        "radius",egoInitial.inertialVelocityRadius));
    runtime = onlineNrmmTrackingRuntime( ...
        "initialize", cfg.observer, options, observerDesign);
    if isfield(initialEgoTruth,'heldActuatorInput')
        % This is known actuator history, not a truth-state measurement.
        % The first IMU sample still belongs to the command already held.
        held=initialEgoTruth.heldActuatorInput(:);
        assert(numel(held)==2 && all(isfinite(held)));
        currentFrame.heldSteeringAngle=held(1);
        currentFrame.heldBrakingRatio=held(2);
    end
    currentOutput = onlineNrmmTrackingRuntime( ...
        "output", runtime, currentFrame);

    context = struct( ...
        "configuration", cfg, ...
        "observerDesign", observerDesign, ...
        "runtime", runtime, ...
        "randomStream", stream, ...
        "currentOutput", currentOutput, ...
        "targetStateFunction", targetStateFunction, ...
        "targetAcquired", targetAcquired, ...
        "targetAcquisitionTime", ...
            localInitialAcquisitionTime(targetAcquired), ...
        "targetLastDetectionTime", ...
            localInitialAcquisitionTime(targetAcquired), ...
        "targetTrackStatus", ...
            localInitialTrackStatus(targetAcquired), ...
        "targetRetirementCount", 0, ...
        "targetLastRetirementTime", NaN, ...
        "initialFramePending", true, ...
        "initialFrame", currentFrame, ...
        "initialAudit", initialAudit, ...
        "previousControllerTime", 0.0, ...
        "previousControllerEgoTruth", initialEgoTruth, ...
        "previousObserverEgoTruth", initialEgoTruth, ...
        "observerSamplesSinceLastControllerTime", 0);
    initialization = struct( ...
        "sensorFrame", currentFrame, ...
        "measurementAudit", initialAudit, ...
        "egoInitialPosition", egoInitial.position, ...
        "egoInitialYaw", egoInitial.yaw, ...
        "egoInitialBodyVelocity", egoInitial.bodyVelocity, ...
        "inertialVelocityRadius",egoInitial.inertialVelocityRadius, ...
        "targetInitialState", targetInitialState, ...
        "targetInitiallyAcquired", targetAcquired, ...
        "observerDesign", observerDesign, ...
        "observerSamplePeriod", samplePeriod);
end

function [context, egoEstimate, targetEstimate, frame, audit] = ...
        localSample(context, time, egoTruth, targetTruth, truthPath)
    % truthPath (optional) is the plant's continuous trajectory over the hold
    % that ends at this controller time: sensor-time states, instantaneous
    % body accelerations a = R(psi)'*pddot, and the input held during it.
    % With it every sensor sample is taken from the true trajectory and
    % carries the held input; without it samples between controller times
    % are interpolated as before and carry no input.
    if nargin < 5,truthPath = [];end
    context = localAdvanceObserverToControllerTime( ...
        context, time, egoTruth, truthPath);
    tolerance = 64.0*eps(max( ...
        1.0, max(abs([time; context.runtime.currentTime]))));
    if abs(time-context.runtime.currentTime) > tolerance
        error("nrmmEstimatorControllerAdapter:offSampleGrid", ...
            "The controller and estimator sample times must remain aligned.");
    end

    if context.initialFramePending
        frame = context.initialFrame;
        audit = context.initialAudit;
        context.initialFramePending = false;
    else
        [pathAcceleration,heldInput] = localPathSample(truthPath, time);
        if isempty(pathAcceleration)
            bodyAcceleration = localSampledBodyAcceleration( ...
                context.previousObserverEgoTruth, egoTruth, ...
                context.configuration.observer.runtime.samplePeriod);
        else
            bodyAcceleration = pathAcceleration;
        end
        [frame, audit] = localSensorFrame( ...
            context.configuration, context.randomStream, time, ...
            egoTruth, bodyAcceleration, targetTruth, heldInput);
    end

    [context, targetJustAcquired] = ...
        localUpdateTargetAcquisition( ...
            context, frame);
    context = localUpdateTargetLifecycle( ...
        context, frame);
    shareMeasurement = context.targetAcquired && ~targetJustAcquired;
    if shareMeasurement
        [nextRuntime,egoEstimate] = onlineNrmmTrackingRuntime("sample",context.runtime,frame);
    else
        egoEstimate = localCurrentEgoEstimate(context.runtime,frame);
    end
    if context.targetAcquired
        rawTargetEstimate = egoEstimate.targetEstimate;
        rawTargetEstimate.source = "Covariant high-gain target observer";
        publicationPolicy = string( ...
            context.configuration.sensor.radar ...
                .targetPublicationPolicy);
        if publicationPolicy ...
                == "currentRadarVisibilityRequiredInternalTrackMayCoast" ...
                && frame.radarDetectionAvailable
            targetEstimate = rawTargetEstimate;
        else
            targetEstimate = struct([]);
        end
    else
        rawTargetEstimate = struct([]);
        targetEstimate = struct([]);
    end
    egoEstimate.rawNrmmTargetEstimate = rawTargetEstimate;
    egoEstimate.targetEstimate = targetEstimate;
    egoEstimate.targetTrackAcquired = context.targetAcquired;
    egoEstimate.targetEstimatePublished = ~isempty(targetEstimate);
    egoEstimate.targetPublicationPolicy = string( ...
        context.configuration.sensor.radar.targetPublicationPolicy);
    egoEstimate.targetAcquisitionTime = ...
        context.targetAcquisitionTime;
    egoEstimate.targetTrackStatus = context.targetTrackStatus;
    egoEstimate.targetTrackCoastAge = ...
        localTargetTrackCoastAge(context, frame.time);
    egoEstimate.targetMaximumCoastDuration = ...
        context.configuration.sensor.radar ...
            .maximumTrackCoastDuration;
    egoEstimate.targetTrackRetirementCount = ...
        context.targetRetirementCount;
    egoEstimate.targetLastRetirementTime = ...
        context.targetLastRetirementTime;
    egoEstimate.perception = struct("time",time, ...
        "range",context.configuration.sensor.radar.rangeMaximum,"completeWithinRange",true);
    truthState = [localEgoPosition(egoTruth);localEgoYaw(egoTruth); ...
        localBodyVelocity(egoTruth);localEgoYawRate(egoTruth)];
    audit.truthEnclosure = auditNrmmTruthEnclosure( ...
        egoEstimate,truthState,targetTruth,context.configuration.observer);
    if ~context.targetAcquired
        context = localAnchorDormantTarget(context);
    end
    observerFrame = frame;
    if ~context.targetAcquired || targetJustAcquired
        observerFrame = localFrameWithoutRadar(frame);
    end
    % Retain the output actually published at this controller time. The
    % internal observer still advances all states/bounds to the next sensor
    % sample, but no consumer uses a second full future-time publication.
    context.currentOutput = egoEstimate;
    if shareMeasurement
        context.runtime = nextRuntime;
    else
        context.runtime = onlineNrmmTrackingRuntime("step",context.runtime,observerFrame);
    end
    context.previousControllerTime = time;
    context.previousControllerEgoTruth = egoTruth;
    context.previousObserverEgoTruth = egoTruth;
end

function context = localAdvanceObserverToControllerTime( ...
        context, controllerTime, controllerEgoTruth, truthPath)
% localAdvanceObserverToControllerTime Process buffered sensor-rate samples.
%
% The plant and controller are evaluated at 10 Hz, whereas the configured
% output-predictor realization runs at 80 Hz. At a controller instant all
% sensor samples from the completed plant interval are causally available.
% The harness reconstructs their ego states by interpolation and evaluates
% the declared analytic target trajectory at each sensor timestamp.

    samplePeriod = ...
        context.configuration.observer.runtime.samplePeriod;
    remainingTime = controllerTime-context.runtime.currentTime;
    tolerance = 100.0*eps(max(1.0, max(abs([ ...
        controllerTime; context.runtime.currentTime; samplePeriod]))));
    if remainingTime < -tolerance
        error("nrmmEstimatorControllerAdapter:nonmonotonicControllerTime", ...
            "Controller times must increase monotonically.");
    end
    missingSampleCount = round(max(0.0, remainingTime)/samplePeriod);
    if abs(remainingTime-missingSampleCount*samplePeriod) > tolerance
        error("nrmmEstimatorControllerAdapter:offObserverSampleGrid", ...
            "Controller times must lie on the observer sample grid.");
    end

    controllerInterval = ...
        controllerTime-context.previousControllerTime;
    if missingSampleCount > 0 && controllerInterval <= 0.0
        error("nrmmEstimatorControllerAdapter:invalidControllerInterval", ...
            "A positive controller interval is required for sensor interpolation.");
    end
    for sampleIdx = 1:missingSampleCount
        sampleTime = context.runtime.currentTime;
        [pathAcceleration,heldInput,pathState] = localPathSample(truthPath, sampleTime);
        if isempty(pathAcceleration)
            fraction = (sampleTime-context.previousControllerTime) ...
                / controllerInterval;
            intermediateEgoTruth = localInterpolateEgoState( ...
                context.previousControllerEgoTruth, controllerEgoTruth, ...
                fraction);
            bodyAcceleration = localSampledBodyAcceleration( ...
                context.previousObserverEgoTruth, intermediateEgoTruth, ...
                samplePeriod);
        else
            intermediateEgoTruth = localStateStruct(pathState);
            bodyAcceleration = pathAcceleration;
        end
        intermediateTargetTruth = context.targetStateFunction( ...
            sampleTime, intermediateEgoTruth);
        [frame, ~] = localSensorFrame( ...
            context.configuration, context.randomStream, sampleTime, ...
            intermediateEgoTruth, bodyAcceleration, ...
            intermediateTargetTruth, heldInput);
        % Track initialization uses only the current observer point. Full
        % output enclosures are published at controller times; every sensor
        % update still measures and propagates the complete bound state.
        [context, targetJustAcquired] = ...
            localUpdateTargetAcquisition( ...
                context, frame);
        context = localUpdateTargetLifecycle( ...
            context, frame);
        observerFrame = frame;
        if ~context.targetAcquired || targetJustAcquired
            observerFrame = localFrameWithoutRadar(frame);
        end
        context.runtime = onlineNrmmTrackingRuntime("step",context.runtime,observerFrame);
        context.previousObserverEgoTruth = intermediateEgoTruth;
    end
    context.observerSamplesSinceLastControllerTime = ...
        missingSampleCount+1;
end

function [acceleration, heldInput, state] = localPathSample(truthPath, time)
% Sample the supplied continuous trajectory at a sensor time, if present.
    acceleration = [];heldInput = [];state = [];
    if isempty(truthPath),return;end
    tolerance = 1e-9*max(1,abs(time));
    index = find(abs(truthPath.times-time) <= tolerance,1);
    if isempty(index),return;end
    acceleration = truthPath.accelerations(:,index);
    heldInput = truthPath.input(:);
    state = truthPath.states(:,index);
end

function state = localStateStruct(x)
    state = struct("position",x(1:2),"yawAngle",x(3), ...
        "longitudinalVelocity",x(4),"lateralVelocity",x(5),"yawRate",x(6));
end

function state = localInterpolateEgoState( ...
        initialState, finalState, fraction)
    if ~isscalar(fraction) || ~isfinite(fraction) ...
            || fraction < 0.0 || fraction > 1.0
        error("nrmmEstimatorControllerAdapter:invalidInterpolation", ...
            "The sensor-time interpolation fraction must be in [0, 1].");
    end
    initialYaw = localEgoYaw(initialState);
    yawDifference = atan2( ...
        sin(localEgoYaw(finalState)-initialYaw), ...
        cos(localEgoYaw(finalState)-initialYaw));
    position = (1.0-fraction)*localEgoPosition(initialState) ...
        + fraction*localEgoPosition(finalState);
    bodyVelocity = (1.0-fraction)*localBodyVelocity(initialState) ...
        + fraction*localBodyVelocity(finalState);
    yawRate = (1.0-fraction)*localEgoYawRate(initialState) ...
        + fraction*localEgoYawRate(finalState);
    state = struct( ...
        "position", position, ...
        "yawAngle", initialYaw+fraction*yawDifference, ...
        "longitudinalVelocity", bodyVelocity(1), ...
        "lateralVelocity", bodyVelocity(2), ...
        "yawRate", yawRate);
end

function estimate = localCurrentEgoEstimate(runtime, frame)
% Tighten the timestamped enclosure with the current sensor frame. This
% read-only output does not integrate the observer or advance its state.
    estimate = onlineNrmmTrackingRuntime("output", runtime, frame);
end

function [context, acquired] = localUpdateTargetAcquisition(context,frame)
    acquired=~context.targetAcquired && frame.radarDetectionAvailable;
    if ~acquired,return;end
    state=[frame.radarRelativePosition(:);zeros(4,1)];
    context.runtime=onlineNrmmTrackingRuntime("resetTarget",context.runtime,state);
    context.targetAcquired=true;
    context.targetAcquisitionTime=frame.time;
end

function context = localUpdateTargetLifecycle(context, frame)
    if ~context.targetAcquired
        context.targetTrackStatus = "dormant";
        return;
    end
    if frame.radarDetectionAvailable
        context.targetLastDetectionTime = frame.time;
        context.targetTrackStatus = "confirmed";
        return;
    end

    coastAge = frame.time-context.targetLastDetectionTime;
    maximumCoastDuration = ...
        context.configuration.sensor.radar ...
            .maximumTrackCoastDuration;
    tolerance = 100.0*eps(max( ...
        1.0, max(abs([frame.time; ...
            context.targetLastDetectionTime; ...
            maximumCoastDuration]))));
    if coastAge <= maximumCoastDuration+tolerance
        context.targetTrackStatus = "coasting";
        return;
    end

    context.targetAcquired = false;
    context.targetTrackStatus = "dormant";
    context.targetRetirementCount = ...
        context.targetRetirementCount+1;
    context.targetLastRetirementTime = frame.time;
    context.targetLastDetectionTime = NaN;
    context = localAnchorDormantTarget(context);
end

function context = localAnchorDormantTarget(context)
    targetState = zeros(6,1);
    context.runtime = onlineNrmmTrackingRuntime("resetTarget", context.runtime, targetState);
end

function age = localTargetTrackCoastAge(context, time)
    if context.targetTrackStatus == "coasting"
        age = time-context.targetLastDetectionTime;
    elseif context.targetTrackStatus == "confirmed"
        age = 0.0;
    else
        age = NaN;
    end
end

function time = localInitialAcquisitionTime(acquired)
    if acquired
        time = 0.0;
    else
        time = NaN;
    end
end

function status = localInitialTrackStatus(acquired)
    if acquired
        status = "confirmed";
    else
        status = "dormant";
    end
end

function frame = localFrameWithoutRadar(frame)
    frame.radarRelativePosition = [NaN, NaN];
    frame.radarDetectionAvailable = false;
end

function [frame, audit] = localSensorFrame( ...
        cfg, stream, time, egoTruth, bodyAcceleration, targetTruth, heldInput)
    if nargin < 7,heldInput = [];end
    unitNoise = localUnitNoise(stream, 9, cfg.noiseModel);
    % Vector sensor maxima are Euclidean radii, matching the observer proof.
    % Independent component draws occupy the inscribed square of each ball.
    unitNoise([1:4,6:9]) = unitNoise([1:4,6:9])/sqrt(2);
    position = localEgoPosition(egoTruth);
    yaw = localEgoYaw(egoTruth);
    yawRate = localEgoYawRate(egoTruth);
    targetPosition = localTargetPosition(targetTruth);
    relativeInertial = targetPosition-position;
    targetRange = norm(relativeInertial);
    rangeTolerance = 100.0*eps(max( ...
        1.0, cfg.sensor.radar.rangeMaximum));
    detected = targetRange <= cfg.sensor.radar.rangeMaximum ...
        + rangeTolerance;
    if detected
        radarRelativePosition = ...
            (localRotation(yaw).'*relativeInertial).' ...
            + cfg.sensor.radar.positionNoiseMaximum ...
                * unitNoise(6:7);
    else
        radarRelativePosition = [NaN, NaN];
    end

    frame = struct( ...
        "time", time, ...
        "xGps", position(1) ...
            + cfg.sensor.gnss.positionNoiseMaximum*unitNoise(1), ...
        "yGps", position(2) ...
            + cfg.sensor.gnss.positionNoiseMaximum*unitNoise(2), ...
        "longitudinalAcceleration", bodyAcceleration(1) ...
            + cfg.sensor.imu.accelerationNoiseMaximum*unitNoise(3), ...
        "lateralAcceleration", bodyAcceleration(2) ...
            + cfg.sensor.imu.accelerationNoiseMaximum*unitNoise(4), ...
        "yawRateMeasured", yawRate ...
            + cfg.sensor.gyroscope.yawRateNoiseMaximum*unitNoise(5), ...
        "radarRelativePosition", radarRelativePosition, ...
        "radarDetectionAvailable", detected);
    if numel(heldInput) == 2
        % The controller's held command is known exactly to the estimator.
        frame.heldSteeringAngle = heldInput(1);
        frame.heldBrakingRatio = heldInput(2);
    end
    audit = struct( ...
        "time", time, ...
        "targetRange", targetRange, ...
        "radarDetectionAvailable", detected, ...
        "radarRangeMaximum", cfg.sensor.radar.rangeMaximum);
    audit.sensorErrorNorms = [ ...
        norm([frame.xGps;frame.yGps]-position); ...
        norm([frame.longitudinalAcceleration;frame.lateralAcceleration]-bodyAcceleration); ...
        abs(frame.yawRateMeasured-yawRate)];
    audit.sensorErrorLimits = [cfg.sensor.gnss.positionNoiseMaximum; ...
        cfg.sensor.imu.accelerationNoiseMaximum; ...
        cfg.sensor.gyroscope.yawRateNoiseMaximum];
    if detected
        audit.sensorErrorNorms(end+1) = norm(radarRelativePosition.' ...
            -localRotation(yaw).'*relativeInertial);
        audit.sensorErrorLimits(end+1) = cfg.sensor.radar.positionNoiseMaximum;
    end
    audit.sampledSensorNoiseWithinBounds = all( ...
        audit.sensorErrorNorms<=audit.sensorErrorLimits+1e-10);
end

function unitNoise = localUnitNoise(stream, count, noiseModel)
    switch lower(string(noiseModel))
        case "none"
            unitNoise = zeros(1, count);
        case "boundeduniform"
            unitNoise = 2.0*rand(stream, 1, count)-1.0;
        otherwise
            error("nrmmEstimatorControllerAdapter:invalidNoiseModel", ...
                "noiseModel must be 'none' or 'boundedUniform'.");
    end
end

function acceleration = localSampledBodyAcceleration( ...
        previousState, currentState, samplePeriod)
% localSampledBodyAcceleration Preserve the sampled rotation correspondence.
%
% The harness interpolates yaw and yaw rate independently between plant
% outputs. Differencing body velocity and then adding the pointwise yaw-rate
% term does not, in general, equal the derivative of the GNSS inertial
% velocity synthesized from those same interpolants. Form the backward
% inertial-velocity difference first, then express that acceleration in the
% current body frame. Consequently the noiseless synthetic measurements
% satisfy aI = R(psi)*aE exactly at every sensor sample.
    previousInertialVelocity = localRotation( ...
        localEgoYaw(previousState))*localBodyVelocity(previousState);
    currentRotation = localRotation(localEgoYaw(currentState));
    currentInertialVelocity = ...
        currentRotation*localBodyVelocity(currentState);
    inertialAcceleration = (currentInertialVelocity ...
        - previousInertialVelocity)/samplePeriod;
    acceleration = currentRotation.'*inertialAcceleration;
end

function acceleration = localNominalBodyAcceleration(state)
    planarCross = [0.0, -1.0; 1.0, 0.0];
    acceleration = localEgoYawRate(state) ...
        * planarCross*localBodyVelocity(state);
end

function position = localEgoPosition(state)
    if isfield(state, "position")
        position = double(state.position(:));
    else
        position = [double(state.positionX); double(state.positionY)];
    end
end

function yaw = localEgoYaw(state)
    if isfield(state, "yawAngle")
        yaw = double(state.yawAngle);
    else
        yaw = double(state.yaw);
    end
end

function yawRate = localEgoYawRate(state)
    yawRate = double(state.yawRate);
end

function velocity = localBodyVelocity(state)
    velocity = [ ...
        double(state.longitudinalVelocity); ...
        double(state.lateralVelocity)];
end

function position = localTargetPosition(target)
    if ~isstruct(target) || numel(target) ~= 1 ...
            || ~isfield(target, "targetPositionInertial")
        error("nrmmEstimatorControllerAdapter:invalidTargetTruth", ...
            "The integration test requires one target truth trajectory.");
    end
    position = double(target.targetPositionInertial(:));
    if numel(position) ~= 2 || any(~isfinite(position))
        error("nrmmEstimatorControllerAdapter:invalidTargetTruth", ...
            "targetPositionInertial must be a finite two-vector.");
    end
end

function localValidateConfiguration(cfg)
    required = ["randomSeed", "noiseModel", "sensor", ...
        "observer"];
    if ~isstruct(cfg) || ~isscalar(cfg) || ~all(isfield(cfg, required))
        error("nrmmEstimatorControllerAdapter:invalidConfiguration", ...
            "cfg must come from estimatorControllerIntegrationConfig.");
    end
    if isfield(cfg, "publishedErrorBound")
        error("nrmmEstimatorControllerAdapter:fixedErrorBoundOverride", ...
            "Remove publishedErrorBound: controller bounds now come from the online estimator.");
    end
    publicationPolicyValid = ...
        isfield(cfg.sensor, "radar") ...
        && isfield(cfg.sensor.radar, "targetPublicationPolicy") ...
        && isscalar(string( ...
            cfg.sensor.radar.targetPublicationPolicy)) ...
        && string(cfg.sensor.radar.targetPublicationPolicy) ...
            == "currentRadarVisibilityRequiredInternalTrackMayCoast";
    trackCoastDurationValid = ...
        isfield(cfg.sensor.radar, "maximumTrackCoastDuration") ...
        && isscalar(cfg.sensor.radar.maximumTrackCoastDuration) ...
        && isfinite(cfg.sensor.radar.maximumTrackCoastDuration) ...
        && cfg.sensor.radar.maximumTrackCoastDuration >= 0.0;
    if cfg.observer.runtime.samplePeriod <= 0.0 ...
            || cfg.sensor.radar.rangeMaximum <= 0.0 ...
            || ~publicationPolicyValid ...
            || ~trackCoastDurationValid
        error("nrmmEstimatorControllerAdapter:invalidConfiguration", ...
            "Invalid sample time or radar range, publication or coast policy.");
    end
end

function rotation = localRotation(yaw)
    rotation = [cos(yaw), -sin(yaw); sin(yaw), cos(yaw)];
end

function localAddProjectPaths()
    repositoryRoot = fileparts(fileparts(mfilename("fullpath")));
    addpath(fullfile(repositoryRoot, "config"));
    addpath(genpath(fullfile(repositoryRoot, "estimator")));
end
