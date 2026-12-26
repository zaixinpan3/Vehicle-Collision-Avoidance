function [command,nominalEnd,prediction,controllerState] = ...
        collisionAvoidanceController(block,targetEstimate,reference,cfg,previousState)
%collisionAvoidanceController Certify and issue one relative feedback law.
% Pass the returned state explicitly at the next decision. A jointSensorBlock-v3
% contains synchronized observations and measured actuator inputs [rad; ratio].
% Start at command.initialRate [rad/s; ratio/s]. For each live measurement call
% [rate,observer] = command.rateAt(observer,sample) using controllerState.observer
% at the entrance. nominalEnd is the nominal input at T, not an issued endpoint.
% A failed strictness check returns only the diagnostic prediction.
    arguments
        block (1,1) struct
        targetEstimate = []
        reference = []
        cfg = []
        previousState = []
    end
    assert(isempty(targetEstimate) && isempty(reference),'pcbf:interface', ...
        'Use raw observations. No external target estimate or route objective is accepted.');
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
            isequal(previousState.kind,"rollingPcbf-v6") && isequaln(previousState.configuration,cfg) ...
            && ~isfield(block,'ellipsoidPrior'),'pcbf:history', ...
            'The state must come from the same fixed-horizon design.');
        segment = previousState.segment;
        contract = previousState.contract;
        y = validateBlock(block,contract.observer);
        observer = checkExecution(previousState,block);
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
        nominalEnd = [];
        controllerState = [];
        return
    end
    policy = struct('startS',block.time,'design',segment,'contract',contract, ...
        'center',plan.center(:,1),'nominalRate',plan.nominalRate(:,1));
    [rate,~] = feedbackRate(policy,0,reading.value);
    command = struct('initial',block.actuatorInput,'initialRate',rate, ...
        'nominalRate',policy.nominalRate,'durationS',segment.h, ...
        'rateAt',@(state,sample) feedbackStep(policy,state,sample));
    finish = segment.phi*policy.center+segment.input*policy.nominalRate;
    nominalEnd = segment.trim(7:8)+finish(7:8);
    controllerState = struct('kind',"rollingPcbf-v6",'configuration',cfg, ...
        'contract',contract,'segment',segment,'observer',observer, ...
        'successor',struct('center',plan.center(:,2)),'command',command);
end

function last = validateBlock(block,o)
    assert(all(isfield(block,{'kind','time','actuatorInput','samples'})) && ...
        isequal(string(block.kind),"jointSensorBlock-v3") && ...
        isstruct(block.samples) && ~isempty(block.samples) && isvector(block.samples), ...
        'pcbf:block','Expected jointSensorBlock-v3 with synchronized readings.');
    validateattributes(block.time,{'double'},{'scalar','real','finite'});
    validateattributes(block.actuatorInput,{'double'},{'size',[2 1],'real','finite'});
    last = block.samples(end);
    validateSample(last,o);
    assert(last.time==block.time && isequal(last.actuatorInput,block.actuatorInput), ...
        'pcbf:time','The final observation must match the block time and actuator input.');
end

function validateSample(y,o)
    assert(isstruct(y) && isscalar(y) && isequal(y.radarAvailable,true), ...
        'pcbf:sensing','Every observation must include the tracked target.');
    validateattributes(y.time,{'double'},{'scalar','finite','real'});
    validateattributes(y.yawRate,{'double'},{'scalar','finite','real'});
    for name = ["position","acceleration","relativePosition","actuatorInput"]
        validateattributes(y.(name),{'double'},{'size',[2 1],'real','finite'});
    end
    if isfield(y,'radarPositionErrorMeters') && ~isempty(y.radarPositionErrorMeters)
        validateattributes(y.radarPositionErrorMeters,{'double'}, ...
            {'scalar','finite','nonnegative','<=',o.radarError});
    end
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

function observer = checkExecution(state,block)
    % Replay exactly the live readouts. Each column records the rate at
    % the start of the corresponding measurement interval.
    d = state.segment;
    observer = state.observer;
    timeTol = 32*eps(max(1,abs(block.time)));
    assert(abs(block.time-observer.time-d.h)<=timeTol, ...
        'pcbf:period','The observations must cover exactly one prediction segment.');
    validateattributes(block.executedRate,{'double'}, ...
        {'size',[2,numel(block.samples)],'real','finite'});
    rate = state.command.initialRate;
    u = state.command.initial;
    for j = 1:numel(block.samples)
        y = block.samples(j);
        assert(isequal(rate,block.executedRate(:,j)), ...
            'pcbf:execution','The reported rate disagrees with the issued feedback.');
        dt = y.time-observer.time;
        % The nominal rate plus its feedback bound limits every increment.
        bound = abs(state.command.nominalRate)+d.rateMargin;
        assert(dt>0 && all(abs(y.actuatorInput-u)<=dt*bound), ...
            'pcbf:execution','The actuator increment exceeds the certified rate envelope.');
        [rate,observer] = state.command.rateAt(observer,y);
        u = y.actuatorInput;
    end
end

function [rate,observer] = feedbackStep(policy,observer,y)
    % Advance only through the new reading. No future fix is used.
    d = policy.design;
    validateSample(y,policy.contract.observer);
    elapsedS = y.time-policy.startS;
    assert(observer.time>=policy.startS && observer.time<y.time && ...
        elapsedS<=d.h+32*eps(max(1,abs(y.time))) && ...
        isequaln(observer.cfg,policy.contract.observer), ...
        'pcbf:time','Use the current observer and a later reading inside the segment.');
    frame = struct('time',y.time,'durations',y.time-observer.time, ...
        'position',y.position,'relativePosition',y.relativePosition, ...
        'yawRate',y.yawRate,'acceleration',y.acceleration);
    [observer,o] = onlineNrmmTrackingRuntime("ellipsoidStep",observer,frame);
    value = measuredState(o,y.yawRate,y.actuatorInput,policy.contract,d);
    [rate,nominal] = feedbackRate(policy,elapsedS,value);
    assert(all(abs(value(7:8)-nominal(7:8))<=sqrt(diag(d.shape(7:8,7:8)))), ...
        'pcbf:execution','Measured actuator input left the certified tube.');
end

function [rate,nominal] = feedbackRate(policy,elapsedS,value)
    d = policy.design;
    flow = expm(elapsedS*d.generator);
    nominal = flow(1:8,:)*[policy.center;policy.nominalRate];
    rate = policy.nominalRate+d.gain*(value-nominal);
    assert(all(isfinite(rate)) && all(abs(rate)<=d.rateLimit), ...
        'pcbf:actuation','Feedback exceeds the rate limits.');
end

function value = measuredState(o,yawRate,u,c,d)
    assert(o.resolved && o.tau>=0 && o.tau<=d.levelCap ...
        && o.courseError<=d.readout(1) && o.speedLower<=c.speedMps(2) ...
        && o.speed+o.rw>=c.speedMps(1) && abs(o.course)<=c.halfWidth(5)+o.courseError, ...
        'pcbf:observation','The readout is outside the certified observer or target domain.');
    value = [real(o.x(1));imag(o.x(1));real(o.x(2));imag(o.x(2));o.course;yawRate;u]-d.trim;
end

function m = relativeReading(o,y,u,c,d)
    m.level = o.tau;
    m.value = measuredState(o,y.yawRate,u,c,d);
    m.vertices = repmat(m.value,1,4);
    m.vertices(5:6,:) = m.vertices(5:6,:)+[o.courseError;d.readout(2)].*[-1 -1 1 1;-1 1 -1 1];
    m.liveM = d.normal'*[real(o.x(1));imag(o.x(1))]-o.rx(1);
    f = d.first;
    budget = (1-f.source)*o.tau+f.source;
    m.firstLossM = f.propagatedM*sqrt(1-d.gamma*o.tau)+f.residualM+f.innovationM*sqrt(budget);
    assert(m.firstLossM+d.returnRoom*norm([d.normal;zeros(6,1)]'/d.factor)<=d.projectionM, ...
        'pcbf:projection','The conditioned projection violates the storage bound.');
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
