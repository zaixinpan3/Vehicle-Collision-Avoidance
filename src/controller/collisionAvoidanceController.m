function [command,predictedInput,prediction,controllerState] = ...
        collisionAvoidanceController(block,targetEstimate,reference,cfg,previousState)
%collisionAvoidanceController Apply the first continuous actuator profile.
% A jointSensorBlock-v2 supplies time (s), actuatorInput [rad; force ratio]
% and synchronized radar, IMU and GNSS samples. At admission also supply
% ellipsoidPrior.contract from rollingPcbfConfig and a covering prior.
% At subsequent boundaries report the executed rate [rad/s; ratio/s].
% Execute command.initial + t*command.rate for 0 <= t <= durationS.
% predictedInput is its endpoint. No later command is open loop.
% An uncertified plan returns its slack but no actuator outputs.
    persistent lastState
    if nargin<2, targetEstimate = []; end
    if nargin<3, reference = []; end
    if nargin<4, cfg = []; end
    usePersistent = nargin<5;
    if usePersistent, previousState = lastState; end
    if ischar(block) || isstring(block)
        assert(isequal(string(block),"resetNominalTrajectory"), ...
            'pcbf:action','Unknown controller action.');
        lastState = [];
        command = []; predictedInput = []; prediction = []; controllerState = [];
        return
    end
    assert(isempty(targetEstimate) && isempty(reference),'pcbf:interface', ...
        'Use raw observations. No external target estimate or route objective is accepted.');
    assert(isstruct(block) && isscalar(block),'pcbf:block','Expected a sensor block.');
    cfg = collisionAvoidanceControllerConfig(cfg);
    if isempty(previousState)
        assert(isfield(block,'ellipsoidPrior'),'collisionAvoidanceController:missingInitialInformation', ...
            'Supply an observer prior and fixed-horizon contract.');
        prior = block.ellipsoidPrior;
        assert(isstruct(prior) && isscalar(prior) && isfield(prior,'contract'), ...
            'ellipsoidPcbf:prior','Missing prediction contract.');
        contract = prior.contract;
        y = validateBlock(block,contract.observer);
        assert(isscalar(block.samples),'pcbf:initial','Supply one synchronized initial reading.');
        observer = initializeObserver(prior,y);
        segment = designPcbfSegment(contract,cfg);
        inherited = [];
    else
        assert(isstruct(previousState) && isfield(previousState,'kind') && ...
            isequal(previousState.kind,"rollingPcbf-v4") && isequaln(previousState.configuration,cfg) ...
            && ~isfield(block,'ellipsoidPrior'),'pcbf:history', ...
            'The state must come from the same fixed-horizon design.');
        segment = previousState.segment;
        contract = previousState.contract;
        y = validateBlock(block,contract.observer);
        observer = advanceObserver(previousState,block,y);
        inherited = previousState.successor;
    end
    o = onlineNrmmTrackingRuntime("ellipsoidOutput",observer);
    reading = relativeReading(o,y,block.actuatorInput,contract,segment);
    plan = solvePredictiveControl(segment,reading,inherited);
    prediction = struct('solver',"sedumi",'horizonSteps',segment.steps, ...
        'timesS',block.time+(0:segment.steps)*segment.h,'pcbfValue',plan.slackM, ...
        'arcSlackM',plan.arcSlackM,'strict',plan.strict,'certificate',plan);
    if ~plan.strict
        command = [];
        predictedInput = [];
        controllerState = previousState;
        return
    end
    command = struct('initial',block.actuatorInput,'rate',plan.rate,'durationS',segment.h);
    predictedInput = command.initial+command.durationS*command.rate;
    lower = [-cfg.outputFeedback.steeringMaximum;cfg.actuation.brakingRatioMinimum];
    upper = [cfg.outputFeedback.steeringMaximum;cfg.actuation.brakingRatioMaximum];
    assert(all([command.initial,predictedInput]>=lower & [command.initial,predictedInput]<=upper,'all'), ...
        'pcbf:actuation','Actuator path exceeds the command box.');
    % Every issued plan has zero slack. Only the successor center is needed.
    controllerState = struct('kind',"rollingPcbf-v4",'configuration',cfg, ...
        'contract',contract,'segment',segment,'observer',observer, ...
        'successor',struct('center',plan.center(:,2)), ...
        'command',command,'actuatorEndpoint',predictedInput);
    if usePersistent, lastState = controllerState; end
end

function last = validateBlock(block,o)
    assert(all(isfield(block,{'kind','time','actuatorInput','samples'})) && ...
        isequal(string(block.kind),"jointSensorBlock-v2") && ...
        isstruct(block.samples) && ~isempty(block.samples) && isvector(block.samples), ...
        'pcbf:block','Expected jointSensorBlock-v2 with synchronized readings.');
    validateattributes(block.time,{'double'},{'scalar','finite','real'});
    validateattributes(block.actuatorInput,{'double'},{'size',[2 1],'finite','real'});
    for j = 1:numel(block.samples)
        y = block.samples(j);
        assert(islogical(y.radarAvailable) && isscalar(y.radarAvailable) && y.radarAvailable, ...
            'pcbf:sensing','Every observation must include the tracked target.');
        validateattributes(y.time,{'double'},{'scalar','finite','real'});
        validateattributes(y.yawRate,{'double'},{'scalar','finite','real'});
        for name = ["position","acceleration","relativePosition"]
            validateattributes(y.(name),{'double'},{'size',[2 1],'finite','real'});
        end
        if isfield(y,'radarPositionErrorMeters') && ~isempty(y.radarPositionErrorMeters)
            validateattributes(y.radarPositionErrorMeters,{'double'}, ...
                {'scalar','finite','nonnegative','<=',o.radarError});
        end
    end
    last = block.samples(end);
    assert(last.time==block.time && all(diff([block.samples.time])>0), ...
        'pcbf:time','Require strictly increasing synchronized time stamps.');
end

function observer = initializeObserver(prior,y)
    o = prior.contract.observer;
    fix = [complex(y.position(1),y.position(2));complex(y.relativePosition(1),y.relativePosition(2))];
    if isfield(prior,'preparation')
        observer = onlineNrmmTrackingRuntime("ellipsoidPrepare",prior.preparation, ...
            [prior.s;prior.a],[prior.rs;prior.ra],o);
        if isfield(prior,'history')
            for j = 1:numel(prior.history)
                observer = onlineNrmmTrackingRuntime("ellipsoidStep",observer,prior.history(j));
            end
        end
        assert(observer.time==y.time && isequal(observer.lastFix,fix), ...
            'pcbf:prior','Preparation and latest readings disagree.');
    else
        assert(~isfield(prior,'history'),'pcbf:prior','A history needs a preparation interval.');
        observer = onlineNrmmTrackingRuntime("ellipsoidInitialize",y.time, ...
            [fix(2);prior.s;prior.a],[o.radarError;prior.rs;prior.ra], ...
            [fix(1);prior.b;prior.q],[o.positionError;prior.rb;prior.rq],o);
    end
end

function observer = advanceObserver(state,block,frame)
    assert(isfield(block,'executedRate') && isequal(state.command.rate,block.executedRate) ...
        && isequal(state.actuatorEndpoint,block.actuatorInput) && ...
        block.samples(1).time>state.observer.time,'pcbf:execution', ...
        'The reported actuator trajectory or sensor history disagrees with the preceding segment.');
    frame.durations = diff([state.observer.time,block.samples.time]);
    frame.yawRate = [block.samples.yawRate];
    frame.acceleration = [block.samples.acceleration];
    frame.fixes = [[block.samples.position];[block.samples.relativePosition]];
    % The optional tire cue assumes one constant input, so it cannot be
    % inferred from just the endpoint of a changing actuator trajectory.
    if isfield(frame,'tire'), frame = rmfield(frame,'tire'); end
    observer = onlineNrmmTrackingRuntime("ellipsoidStep",state.observer,frame);
end

function m = relativeReading(o,y,u,c,d)
    assert(o.resolved && o.upcoming.forward && o.tau>=0 && o.tau<=d.levelCap ...
        && o.courseError<=d.readout(1) && o.speedLower<=c.speedMps(2) ...
        && o.speed+o.rw>=c.speedMps(1) && abs(o.course)<=c.halfWidth(5)+o.courseError, ...
        'pcbf:observation','The readout is outside the certified observer or target domain.');
    m.level = o.tau;
    m.value = [real(o.x(1));imag(o.x(1));real(o.x(2));imag(o.x(2));o.course;y.yawRate;u]-d.trim;
    m.vertices = repmat(m.value,1,4);
    m.vertices(5:6,:) = m.vertices(5:6,:)+[o.courseError;d.readout(2)].*[-1 -1 1 1;-1 1 -1 1];
    m.liveM = d.normal'*[real(o.x(1));imag(o.x(1))]-o.rx(1);
    f = d.first;
    budget = (1-f.source)*o.tau+f.source;
    conditionalM = f.propagatedM*sqrt(1-d.gamma*o.tau)+f.residualM+f.innovationM*sqrt(budget);
    m.firstLossM = min(d.projectionM,conditionalM+d.shiftM);
    heading = pcbfTargetHeading(o.v,o.rv,o.x(2),o.x(3),o.p,c.observer.rearDistance);
    slip = [max(o.sideslip(1),heading.sideslipIntervalRad(1)), ...
        min(o.sideslip(2),heading.sideslipIntervalRad(2))];
    n = complex(d.normal(1),d.normal(2));
    acceleration = c.observer.flow.lc;
    % In the entrance axes the course rate is at most |acceleration|/speed
    % in magnitude. The speed band covers the entire segment.
    halfAngleRad = o.courseError+[0,d.h*acceleration/c.speedMps(1)];
    courseRad = o.course+[-halfAngleRad;halfAngleRad];
    m.geometry = pcbfTargetHold(d.geometry.target,n,courseRad,slip, ...
        d.geometry.accelerationMps2,acceleration);
end
