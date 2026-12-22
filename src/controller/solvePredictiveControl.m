function [result,diagnostics,problem] = solvePredictiveControl(interface,request)
%solvePredictiveControl Predictive clearance with two explicit interfaces.
% "retained" solves the fixed-tube LP/QP experiment in verifyRetainedPcbf.
% "outputFeedback" uses the raw sensor interface with CasADi/IPOPT.
% A scalar clearance concession vanishes at the original admission deadline.
% Both interfaces retain the original frame until handoff.
    if nargin==2 && (ischar(interface) || isstring(interface)) && isequal(string(interface),"retained")
        result = localRetainedStep(request);
        diagnostics = result.info;
        problem = [];
        return
    end
    assert(nargin==2 && (ischar(interface) || isstring(interface)) && isequal(string(interface),"outputFeedback"), ...
        'collisionAvoidanceController:invalidSolverInterface','Expected the outputFeedback interface.');
    if ~isfield(request,'callTimer'),request.callTimer=tic;end
    cfg=collisionAvoidanceControllerConfig(request.cfg);
    diagnostics=[];problem=[];
    assert(ismember(string(request.operation),["step","prepareStep"]), ...
        'collisionAvoidanceController:invalidAction','Expected a raw sensor step.');
    assert(isempty(request.previousState) || (isfield(request.previousState,'kind') && ...
        isequal(request.previousState.kind,"tubePcbf-v9")), ...
        'ellipsoidPcbf:continuation','Expected a retained interval certificate. Start a new plan after a format change.');
    assert(~isfield(request.block,'initialEgoState') && ~isfield(request.block,'initialHypotheses') && ...
        (~isempty(request.previousState) || isfield(request.block,'ellipsoidPrior')), ...
        'collisionAvoidanceController:missingInitialInformation','Admission requires one ellipsoid prior.');
    [result,diagnostics] = localEllipsoidStep(request,cfg);
end

function localOfValidateBlock(block,cfg)
    assert(isstruct(block) && isscalar(block) && ...
        all(isfield(block,{'kind','time','heldInput','samples'})), ...
        'collisionAvoidanceController:invalidSensorBlock','A timestamped raw block and previous input are required.');
    validateattributes(block.time,{'double'},{'scalar','real','finite'});
    validateattributes(block.heldInput,{'double'},{'size',[2,1],'real','finite'});
    assert(abs(block.heldInput(2))<=1,'collisionAvoidanceController:invalidSensorBlock','Invalid previous force ratio.');
    if isfield(block,'proposedInput')
        validateattributes(block.proposedInput,{'double'},{'size',[2 1],'real','finite'});
    end
    assert(isstruct(block.samples) && ~isempty(block.samples), ...
        'collisionAvoidanceController:invalidSensorBlock','The sensor block cannot be empty.');
    for j=1:numel(block.samples)
        y=block.samples(j);
        assert(all(isfield(y,{'time','position','acceleration','yawRate','relativePosition','radarAvailable'})), ...
            'collisionAvoidanceController:invalidSensorBlock','Every raw reading must include its detection flag.');
        validateattributes(y.time,{'double'},{'scalar','real','finite'});
        validateattributes(y.position,{'double'},{'size',[2,1],'real','finite'});
        validateattributes(y.acceleration,{'double'},{'size',[2,1],'real','finite'});
        validateattributes(y.yawRate,{'double'},{'scalar','real','finite'});
        validateattributes(y.radarAvailable,{'logical'},{'scalar'});
        if isfield(y,'radarPositionErrorMeters') && ~isempty(y.radarPositionErrorMeters)
            validateattributes(y.radarPositionErrorMeters,{'double'},{'real','scalar','finite','nonnegative'});
        end
        if isfield(y,'relativeHeading') && ~isempty(y.relativeHeading)
            validateattributes(y.relativeHeading,{'double'},{'real','scalar'});
            assert(isnan(y.relativeHeading) || (y.radarAvailable && isfinite(y.relativeHeading)), ...
                'collisionAvoidanceController:invalidSensorBlock','A relative heading requires a detected target.');
        end
        if y.radarAvailable
            validateattributes(y.relativePosition,{'double'},{'size',[2,1],'real','finite'});
        end
    end
    assert(cfg.model.speedMinimum==0,'collisionAvoidanceController:terminalRestExcluded', ...
        'The joint deployment uses a forward-only physical domain with zero minimum speed.');
end

function controls = localRateLimit(controls,previous,holds,cfg)
    rates=[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
    lower=[-cfg.outputFeedback.steeringMaximum;max(-1,cfg.actuation.brakingRatioMinimum)];
    upper=[cfg.outputFeedback.steeringMaximum;min(1,cfg.actuation.brakingRatioMaximum)];
    if all(isinf(rates))
        controls=max(lower,min(upper,controls));
        return
    end
    for i=1:numel(holds)
        change=rates*(cfg.controller.sampleTime*holds(i));
        controls(:,i)=max(previous-change,min(previous+change,controls(:,i)));
        controls(:,i)=max(lower,min(upper,controls(:,i)));
        previous=controls(:,i);
    end
end

function inputs = localCruiseSeed(x,previous,count,lane,cfg)
    frame=predictiveSafetyGeometry.roadFrame(lane,struct('lateralClearance',[]));
    nominal=struct('state',[0;0;0;cfg.referenceSpeed;0;0],'curvature',frame(4));
    model = struct('cfg',cfg,'nominalReference',nominal);
    trimOffset = localCruiseOffset(cfg,frame(4));
    inputs=zeros(2,count);prior=previous;
    for i=1:count
        projection=predictiveSafetyGeometry.project(x(1:2),lane);
        acceleration=predictiveSafetyGeometry.routeAcceleration(x,projection,model);
        guided=nonlinearBicycleModel.accelerationGuidance(x,acceleration,prior,cfg);
        prior=localRateLimit(guided+trimOffset,prior,1,cfg);
        inputs(:,i)=prior;
        if i<count,x=nonlinearBicycleModel.fialaSample(x,prior,cfg);end
    end
end

function offset=localCruiseOffset(cfg,curvature)
    % Anchor route feedback at the physical steady turn. Its longitudinal
    % inverse accounts for road load but omits the tangential tire forces.
    offset=zeros(2,1);
    if curvature==0,return;end
    persistent lastCfg lastCurvature lastOffset
    if isequal(lastCurvature,curvature) && isequaln(lastCfg,cfg),offset=lastOffset;return;end
    try
        trim=nonlinearBicycleModel.operatingPoint(cfg,curvature);
        acceleration=[0;curvature*cfg.referenceSpeed^2];
        guided=nonlinearBicycleModel.accelerationGuidance(trim.state,acceleration,trim.input,cfg);
        offset=trim.input-guided;
    catch exception
        if ~strcmp(exception.identifier,'collisionAvoidanceController:unrealizableReference'),rethrow(exception);end
    end
    lastCfg=cfg;lastCurvature=curvature;lastOffset=offset;
end

function [result,info] = localEllipsoidStep(request,cfg)
% Independent covers. Only physical time, plant contract, target identity
% and applied input must match the stored plan. Never recenter its proof.
    block = request.block;
    previous = request.previousState;
    h = cfg.controller.sampleTime;
    % The last certified hold can transfer to a sensor-independent
    % neutral domain. Keep the last estimate timestamp distinct from time
    % in this absorbing control mode.
    neutral = ~isempty(previous) && previous.storedPlan.first>=size(previous.storedPlan.originalInputs,2);
    if neutral
        validateattributes(block.time,{'double'},{'scalar','real','finite'});
        validateattributes(block.heldInput,{'double'},{'size',[2 1],'real','finite'});
    else
        localOfValidateBlock(block,cfg);
        y = block.samples(end);
        assert(y.time==block.time && y.radarAvailable, ...
            'ellipsoidPcbf:frame','A synchronized in-range position fix is required.');
    end
    stored = [];
    if isempty(previous)
        assert(isscalar(block.samples),'ellipsoidPcbf:initial','Supply one admission reading.');
        prior = block.ellipsoidPrior;
        assert(isstruct(prior) && isscalar(prior) && isfield(prior,'contract'), ...
            'ellipsoidPcbf:prior','Supply an admission prior with its terminal contract.');
        contract = prior.contract;
        localCheckContract(contract,cfg);
        assert(all(isfield(prior,{'s','a','rs','ra'})) && ...
            ~isfield(block,'initialHypotheses') && ~isfield(block,'initialEgoState'), ...
            'ellipsoidPcbf:prior','Supply a single complete ellipsoid prior.');
        options = contract.observer;
        assert(options.sampleTime==h,'ellipsoidPcbf:period','Observer and control holds must match.');
        assert(options.rearDistance==cfg.target.rearAxleDistance, ...
            'ellipsoidPcbf:contract','Target geometry differs from the design.');
        if isfield(prior,'preparation')
            observer = onlineNrmmTrackingRuntime("ellipsoidPrepare",prior.preparation, ...
                [prior.s;prior.a],[prior.rs;prior.ra],options);
            if isfield(prior,'history')
                for j = 1:numel(prior.history)
                    observer = onlineNrmmTrackingRuntime("ellipsoidStep",observer,prior.history(j));
                end
            end
            fix = [complex(y.position(1),y.position(2));complex(y.relativePosition(1),y.relativePosition(2))];
            assert(observer.time==y.time && isequal(observer.lastFix,fix), ...
                'ellipsoidPcbf:prior','Preparation history must end at the admission fix.');
        else
            assert(all(isfield(prior,{'b','q','rb','rq'})) && ~isfield(prior,'history'), ...
                'ellipsoidPcbf:prior','Supply a preparation interval or covering ego prior.');
            observer = onlineNrmmTrackingRuntime("ellipsoidInitialize",y.time, ...
                [complex(y.relativePosition(1),y.relativePosition(2));prior.s;prior.a], ...
                [options.radarError;prior.rs;prior.ra], ...
                [complex(y.position(1),y.position(2));prior.b;prior.q], ...
                [options.positionError;prior.rb;prior.rq],options);
        end
        budget = cfg.outputFeedback.initializationSolveSeconds;
    else
        lastTime = previous.observer.time;
        if isfield(previous,'neutralTime'),lastTime = previous.neutralTime;end
        compatible = previous.configuration;
        compatible.outputFeedback.maximumSolveSeconds = cfg.outputFeedback.maximumSolveSeconds;
        assert(previous.kind=="tubePcbf-v9" && isequaln(compatible,cfg) && ...
            isequaln(request.reference,previous.reference) && ~isfield(block,'ellipsoidPrior') && ...
            isequal(previous.appliedInput,block.heldInput) && abs(block.time-lastTime-h)<1e-10, ...
            'ellipsoidPcbf:continuation','The stored certificate does not match this interval.');
        contract = previous.contract;
        observer = previous.observer;
        plan = previous.storedPlan;
        checked = zeros(2,0);
        expected = plan.terminal.input;
        if plan.first<=size(plan.originalInputs,2)
            checked = plan.originalInputs(:,plan.first)+plan.tube.steps(plan.first).gain* ...
                (plan.readout-plan.nominal(:,plan.first));
            expected = checked;
        end
        assert(isequal(checked,plan.inputs) && plan.terminal.valid && ...
            isequal(size(plan.endpointShortfall),[2 contract.steps]) && ...
            all(isfinite(plan.endpointShortfall) & plan.endpointShortfall>=0,'all') && ...
            plan.deadlineSteps==max(0,plan.tube.deadlineSteps-plan.first+1) && ...
            previous.pcbfValue==predictiveSafetyGeometry.planScore(plan), ...
            'ellipsoidPcbf:continuation','Invalid stored tube or handoff.');
        consistent = plan.first>=1 && abs(plan.times(plan.first)-observer.time)<1e-9;
        if isfield(previous,'neutralTime'),consistent = isempty(plan.inputs);end
        assert(isequal(expected,block.heldInput) && consistent, ...
            'ellipsoidPcbf:continuation','Stored inputs and executed prefix disagree.');
        plan.deadlineSteps = max(0,plan.deadlineSteps-1);
        if neutral
            witness = plan.terminal;
            plan.first = numel(plan.times);
            plan.inputs = zeros(2,0);
            previous.storedPlan = plan;
            previous.pcbfValue = 0;
            assert(witness.valid,'ellipsoidPcbf:neutral','Missing neutral membership witness.');
            previous.neutralTime = block.time;
            previous.appliedInput = witness.input;
            info = struct('source',"terminalNeutral",'status',"retained",'shortfallSum',0,'remainingSteps',0, ...
                'peak',0,'deadlineSteps',0,'targetClearanceCertified',true, ...
                'continuousSeparationCertified',true,'continuousClearanceCertified',true, ...
                'pcbfValue',0,'certificate',plan);
            result = struct('command',witness.input,'inputs',witness.input, ...
                'state',previous,'prediction',info);
            return
        end
        frame = y;
        frame.durations = diff([observer.time,block.samples.time]);
        frame.yawRate = [block.samples.yawRate];
        frame.acceleration = [block.samples.acceleration];
        assert(all([block.samples.radarAvailable]),'ellipsoidPcbf:frame', ...
            'The continuous reconstruction needs every synchronized radar fix.');
        if isfield(block.samples,'radarPositionErrorMeters')
            assert(all([block.samples.radarPositionErrorMeters]<=observer.cfg.radarError), ...
                'ellipsoidPcbf:noise','A radar fix exceeds the design bound.');
        end
        frame.fixes = [[block.samples.position];[block.samples.relativePosition]];
        frame.tire = localTireContract(block.heldInput,contract.parameterRadius,cfg);
        [observer,~,request.increment] = onlineNrmmTrackingRuntime("ellipsoidStep",observer,frame);
        plan.first = plan.first+1;
        plan.angle = plan.angle+request.increment.yawRadians;
        stored = localFeedback(plan,observer,y.yawRate);
        rate = h*[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
        assert(all(abs(stored.inputs(:,1)-block.heldInput)<=rate), ...
            'tubePcbf:slew','Stored command transition exceeds the rate limit.');
        budget = cfg.outputFeedback.maximumSolveSeconds;
    end
    if isfield(y,'radarPositionErrorMeters') && ~isempty(y.radarPositionErrorMeters)
        assert(y.radarPositionErrorMeters<=observer.cfg.radarError, ...
            'ellipsoidPcbf:noise','Radar error exceeds the observer contract.');
    end
    best = stored;
    info = struct('solver',"casadiIpoptTubePcbf",'source',"suffix",'status',"deadline");
    if isempty(stored) || (~isempty(stored.inputs) && toc(request.callTimer)<budget)
        try
            data = localEllipsoidData(observer,y.yawRate,contract,cfg,request);
            [fresh,info.status] = localTubeSearch(data,stored,cfg,request.callTimer,budget);
            if ~isempty(fresh) && (isempty(best) || (toc(request.callTimer)<budget && ...
                    localDeviation(fresh,data.proposal,cfg)<localDeviation(best,data.proposal,cfg)))
                best = fresh;
                info.source = "fresh";
            end
        catch exception
            if isempty(best),rethrow(exception);end
            info.status = "retained after "+string(exception.identifier);
            info.detail = exception.message;
        end
    end
    assert(~isempty(best),'ellipsoidPcbf:noCertificate', ...
        'No complete maneuver including an invariant terminal handoff was certified.');
    [total,peak,remaining] = predictiveSafetyGeometry.planCost(best);
    score = predictiveSafetyGeometry.planScore(best);
    assert(isfinite(score) && best.tube.design-score>=cfg.outputFeedback.clearanceMeters, ...
        'ellipsoidPcbf:noCertificate','The clearance schedule falls below the required minimum.');
    info.deadlineSteps = best.deadlineSteps;
    commands = best.inputs;
    if isempty(commands)
        commands = best.terminal.input;
        info.source = "terminal";
    end
    info.shortfallSum = total;
    info.remainingSteps = remaining;
    info.continuousSeparationCertified = true;
    info.continuousClearanceCertified = true;
    info.targetClearanceCertified = score==0;
    info.peak = peak;
    info.pcbfValue = score;
    info.certificate = best;
    state = struct('kind',"tubePcbf-v9",'configuration',cfg,'contract',contract, ...
        'observer',observer,'storedPlan',best,'appliedInput',commands(:,1), ...
        'reference',request.reference,'pcbfValue',score);
    result = struct('command',commands(:,1),'inputs',commands,'state',state,'prediction',info);
end

function plan = localFeedback(plan,observer,rate)
    % Evaluate only the active command. All future commands are policies.
    j = plan.first;
    step = plan.tube.steps(j);
    o = onlineNrmmTrackingRuntime("ellipsoidOutput",observer);
    rotation = exp(1i*plan.angle);
    position = step.target-rotation*o.x(1);
    % A substitute velocity must fit the joint radar support in every
    % direction, even when the position projection is arbitrarily large.
    velocity = o.v;
    if o.rv>step.velocityGate
        velocity = conj(rotation)*step.velocity-o.x(2);
    end
    measured = [real(position);imag(position);plan.angle;real(velocity);imag(velocity);rate];
    error = measured-plan.nominal(:,j);
    correction = step.gain*error;
    assert(norm(chol(step.metric)*error)<=step.tracking && all(abs(correction)<=step.margin), ...
        'tubePcbf:readout','The measurement exceeds the retained feedback bounds.');
    plan.inputs = plan.originalInputs(:,j)+correction;
    plan.readout = measured;
end

function model = localTireContract(input,radius,cfg)
    tire = nonlinearBicycleModel.tireParameters(cfg);
    force = tire.longitudinalForceScale;
    ratio = abs(input(2));
    model = struct('mass',cfg.vehicle.m,'lf',cfg.vehicle.lf,'lr',cfg.vehicle.lr, ...
        'sideslip',cfg.model.sideslipMaximum,'steer',input(1), ...
        'minimum',0, ...
        'front',ratio*force(1)*(1+radius(3)), ...
        'capacity',sqrt(1-ratio^2)*force(2)*(1-radius(4)), ...
        'stiffness',tire.corneringStiffness(2)*(1-radius(2)));
end

function localCheckContract(c,cfg)
    required = {'steps','parameterRadius','terminalDomain','normal','observer'};
    assert(isstruct(c) && isscalar(c) && all(isfield(c,required)) && ...
        isempty(setdiff(fieldnames(c),[required {'tube','terminalAnchor'}])) && isfield(c.observer,'flow'), ...
        'tubePcbf:contract','Supply a continuous observer and the terminal state domain.');
    localTubeOptions(c);
    validateattributes(c.steps,{'double'},{'scalar','integer','nonnegative','<=',cfg.controller.maximumHorizonSteps});
    if isfield(c,'terminalAnchor')
        validateattributes(c.terminalAnchor,{'double'},{'scalar','integer','nonnegative','<=',c.steps});
    end
    validateattributes(c.parameterRadius,{'double'},{'size',[4 1],'real','finite','nonnegative','<',1});
    validateattributes(c.terminalDomain,{'double'},{'size',[4 2],'real','finite'});
    validateattributes(c.normal,{'double'},{'size',[2 1],'real','finite'});
    assert(isfinite(norm(c.normal)) && norm(c.normal)>0 && all(c.terminalDomain(:,1)<=c.terminalDomain(:,2)), ...
        'ellipsoidPcbf:contract','Invalid terminal continuation contract.');
    limits = [c.observer.positionError;c.observer.accelerationError; ...
        c.observer.yawRateError;c.observer.radarError];
    assert(all(limits>=cfg.outputFeedback.noiseBounds), ...
        'ellipsoidPcbf:noise','Include all sensor, residual bias and IMU hold errors.');
end

function data = localEllipsoidData(state,yawRate,c,cfg,request)
    o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
    count = c.steps;
    data.time = (0:count)*cfg.controller.sampleTime;
    data.target = predictiveSafetyGeometry.ellipsoidForecast(state,data.time);
    if ~isempty(request.previousState)
        data.target.prior = predictiveSafetyGeometry.transportForecast( ...
            request.previousState.observer,request.increment,data.time);
        data.target.tangent = data.time*o.v;
    end
    data.initial = [zeros(3,1);real(o.v);imag(o.v);yawRate];
    data.previous = request.block.heldInput;
    data.observer = state;
    data.contract = c;
    data.shapes = [cfg.vehicle.length/2 cfg.target.defaultLength/2; ...
        cfg.vehicle.width/2 cfg.target.defaultWidth/2;cfg.vehicle.rectangleOffset(:) zeros(2,1)];
    if count==0
        data.nominal = zeros(2,0);
        data.guide = data.nominal;
        return
    end
    % One fixed cruise reference, independent of the solver trajectory.
    path = request.reference;
    if isempty(path),path = [-1000 0;1000 0];end
    ego = [real(o.egoPosition);imag(o.egoPosition);angle(o.heading);data.initial(4:6)];
    stub = struct('position',ego(1:2),'yaw',ego(3),'speed',ego(4), ...
        'lateralVelocity',ego(5),'yawRate',ego(6));
    [~,lane] = readControllerInputs(stub,[],path,cfg);
    data.nominal = localCruiseSeed(ego,data.previous,count,lane,cfg);
    data.proposal = data.nominal(:,1);
    if isfield(request.block,'proposedInput')
        data.proposal = request.block.proposedInput;
    end
    % Single avoidance seed in decision coordinates.
    data.guide = data.nominal;
    x = data.initial;
    last = data.previous;
    for j = 1:count
        t = data.target;
        center = t.center(j)+data.time(j)*o.v;
        target = [real(center);imag(center);t.yaw(j);mean(t.speed(:,j)); ...
            mean(t.acceleration);mean(o.sideslip);cfg.target.rearAxleDistance;data.shapes(:,2)];
        if ~o.resolved,target(6) = 0;end
        [acceleration,~] = predictiveSafetyGeometry.velocityObstacleField( ...
            x,target,cfg,zeros(2,1),t.radius(j),[]);
        desired = nonlinearBicycleModel.accelerationGuidance(x,acceleration,last,cfg);
        last = localRateLimit(desired,last,1,cfg);
        data.guide(:,j) = last;
        x = nonlinearBicycleModel.fialaSample(x,last,cfg);
    end
end

function options = localTubeOptions(c)
    % These widths define a trial, never a clipping of the initial cover.
    options = struct('stateWidth',[.04;.45;.12;.08],'inputWidth',[.01;.05]);
    if isfield(c,'tube')
        assert(isstruct(c.tube) && isscalar(c.tube),'tubePcbf:contract','Expected one tube design.');
        for name = string(fieldnames(c.tube)).'
            assert(isfield(options,name),'tubePcbf:contract','Unknown tube field %s.',name);
            options.(name) = c.tube.(name);
        end
    end
    validateattributes(options.stateWidth,{'double'},{'real','finite','size',[4 1],'positive'});
    validateattributes(options.inputWidth,{'double'},{'real','finite','size',[2 1],'positive'});
end

function [best,status] = localTubeSearch(data,stored,cfg,timer,budget)
    % The deadline belongs to the encounter, even when the horizon restarts.
    count = data.contract.steps;
    p = localTubeRows(data,localTubeOptions(data.contract),cfg);
    best = [];
    status = "terminal or operating bounds unavailable";
    if isempty(p),return;end
    seed = data.guide(:);
    admission = isempty(stored);
    if admission
        p.deadlineSteps = count;
        cap = min(cfg.outputFeedback.clearanceReserveMeters,p.design-cfg.outputFeedback.clearanceMeters);
    else
        p.deadlineSteps = stored.deadlineSteps;
        cap = predictiveSafetyGeometry.planScore(stored);
    end
    if count==0
        best = localTubeCandidate(p,seed);
        status = "direct handoff";
        return
    end
    proposal = data.proposal;
    a = p.deficit(:,2:end);
    offset = p.deficit(:,1);
    n = 2*count;
    weights = predictiveSafetyGeometry.deadlineWeights(count,p.deadlineSteps);
    w = weights(:);
    lpSize = 0;
    if admission && cap>0
        % Minimize one concession in metres. The terminal and deadline
        % rows carry no slack. Verify the controls independently of IPOPT.
        lpSize = n+1;
        best = choose(best,seed,true);
        best = choose(best,data.nominal(:),true);
        if ~isempty(best),seed = best.originalInputs(:);end
        rows = [p.hard zeros(size(p.hard,1),1);a -w;zeros(2,n) [-1;1]];
        bound = [p.limit;-offset;0;cap];
        [value,status] = localTubeOptimize(rows,bound,[seed;cap],[],timer,budget,cfg);
        if ~isempty(value),best = choose(best,value(1:n),true);end
        if ~isempty(best)
            seed = best.originalInputs(:);
            cap = predictiveSafetyGeometry.planScore(best);
        end
    end

    % A verified seed can survive either a timeout or an unfinished solve.
    best = choose(best,seed,false);
    best = choose(best,data.nominal(:),false);
    rows = [p.hard;a];
    bound = [p.limit;w*cap-offset];
    [value,projection] = localTubeOptimize(rows,bound,seed,proposal,timer,budget,cfg);
    if lpSize>0
        status = status+" / "+projection;
    else
        status = projection;
    end
    if ~isempty(value),best = choose(best,value,false);end
    if isempty(best),return;end
    best.programSizes = [lpSize n];
    best.creationCapMeters = cap;
    best.proposal = proposal;
    if admission,best.admissionInput = seed(1:2);end

    function selected = choose(selected,v,minimizeScore)
        trial = localTubeCandidate(p,v);
        if isempty(trial),return;end
        score = predictiveSafetyGeometry.planScore(trial);
        if ~isfinite(score) || score>cap,return;end
        if isempty(selected) || ...
                (minimizeScore && score<predictiveSafetyGeometry.planScore(selected)) || ...
                (~minimizeScore && localDeviation(trial,proposal,cfg)<localDeviation(selected,proposal,cfg))
            selected = trial;
        end
    end
end

function cost = localDeviation(plan,proposal,cfg)
    cost = sum(((plan.inputs-proposal)./[cfg.outputFeedback.steeringMaximum;1]).^2);
end

function [value,status] = localTubeOptimize(rows,bound,initial,proposal,timer,budget,cfg)
    % Replay every solution independently, including unfinished solver iterates.
    value = [];
    status = "deadline";
    if toc(timer)>=budget,return;end
    v = casadi.SX.sym('tube',numel(initial),1);
    if isempty(proposal)
        objective = v(end);
    else
        deviation = (v(1:2)-proposal)./[cfg.outputFeedback.steeringMaximum;1];
        objective = deviation.'*deviation;
    end
    problem = struct('x',v,'f',objective,'g',densify(sparse(rows)*v));
    options = struct('print_time',false,'error_on_fail',false, ...
        'ipopt',struct('sb','yes','print_level',0,'max_iter',cfg.outputFeedback.nlpMaximumIterations, ...
        'tol',cfg.outputFeedback.nlpTolerance,'bound_relax_factor',0));
    if isfinite(budget),options.ipopt.max_wall_time = max(eps,budget-toc(timer));end
    try
        solver = casadi.nlpsol('tubePcbf','ipopt',problem,options);
        if toc(timer)>=budget,return;end
        solution = solver('x0',initial,'ubg',bound,'lbg',-inf(size(bound)));
        stats = solver.stats();
    catch exception
        % An unsuccessful refinement must not erase a verified candidate.
        status = "solver error "+string(exception.message);
        return
    end
    status = string(stats.return_status);
    if toc(timer)<budget,value = full(solution.x);end
end


function plan = localTubeCandidate(p,v)
    plan = [];
    if any(~isfinite(v)) || any(~(p.hard*v<=p.limit)),return;end
    controls = reshape(v,2,[]);
    nominal = p.initial;
    signed = zeros(2,numel(p.steps));
    for i = 1:numel(p.steps)
        step = p.steps(i);
        if any(~(step.monitor*[nominal(:,i);controls(:,i)]<=step.room)),return;end
        nominal(:,i+1) = step.phi*nominal(:,i)+step.gamma*controls(:,i)+step.bias;
        pose = nominal(1:3,i:i+1);
        projected = step.normal.'*pose(1:2,:)+step.yawSlope.*pose(3,:);
        signed(:,i) = (p.design-step.targetBound+step.padding+projected+step.interpolation).';
    end
    if any(~isfinite(nominal),'all') || any(~isfinite(signed),'all'),return;end
    term = p.terminal;
    final = nominal(:,end);
    entry = term.target-final(1:2);
    term.slack = term.faces*entry-term.bound-term.offset-term.gamma*final(4)-term.padding;
    % Unit normals imply a ball of radius min(slack) remains inside the region.
    term.gap = p.design+min(term.slack);
    term.valid = all(isfinite(term.slack) & term.slack>=0) && all(final(3:6)-term.radius>=term.domain(:,1) & ...
        final(3:6)+term.radius<=term.domain(:,2));
    if ~term.valid,return;end
    worst = max(signed,[],1).';
    plan = struct('times',p.times,'first',1,'originalInputs',controls, ...
        'inputs',controls(:,1:min(1,end)),'readout',p.initial,'angle',0,'gaps',p.design-worst, ...
        'endpointShortfall',max(0,signed),'deadlineSteps',p.deadlineSteps, ...
        'nominal',nominal,'shortfall',max(0,worst),'terminal',term,'tube',p, ...
        'scope',"Continuous hold clearance. Conditional on model and sensor bounds. Rounding unverified.");
end

function p = localTubeRows(data,options,cfg)
    % Six real coordinates: ego displacement from the plan origin (m),
    % lifted yaw (rad), body velocity (m/s), yaw rate (rad/s).
    p = [];
    state = data.observer;
    o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
    c = data.contract;
    m = c.steps;
    n = 2*m;
    h = cfg.controller.sampleTime;
    d = cfg.outputFeedback.clearanceMeters+cfg.outputFeedback.clearanceReserveMeters;
    sensor = state.cfg;
    range = min(sensor.rangeMax,cfg.collision.encounterRangeMeters);
    rate = h*[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
    [lo,hi] = nonlinearBicycleModel.inputBounds(cfg);
    hi(1) = cfg.outputFeedback.steeringMaximum;
    lo(1) = -hi(1);
    domain = c.terminalDomain;
    t = data.target;
    if ~o.resolved || any(~isfinite(o.parameterBox),'all') || 1+o.parameterBox(1,1)*data.time(end)<=0 || ...
            any(t.speed(1,:)<=0) || any(lo>0 | hi<0) || any(t.speed(2,:)>sensor.targetSpeedMax)
        return
    end

    % Freeze the guide before constructing the time-varying CLF.
    reference = data.initial;
    models = cell(1,m);
    steps = cell(1,m);
    for i = 1:m
        [models{i},reference(:,i+1)] = localTubeField(reference(:,i),data.guide(:,i),options,c,cfg);
        steps{i} = localHold(models{i},cfg);
    end
    q = diag([repmat(cfg.outputFeedback.trackingPositionMeters,2,1);options.stateWidth].^(-2));
    r = diag(options.inputWidth.^(-2));
    metric = q;
    for i = m:-1:1
        step = steps{i};
        step.nextMetric = metric;
        [step.gain,metric,step.rho] = predictiveSafetyGeometry.incrementalFeedback( ...
            step.phi,step.gamma,metric,q,r);
        step.metric = metric;
        steps{i} = step;
    end
    hard = cell(m+1,1);
    deficit = zeros(2*m,n+1);
    endpoints = cell(1,m+1);
    z = [data.initial zeros(6,n)];
    previous = [data.previous zeros(2,n)];
    previousMargin = zeros(2,1);
    % The first nine columns are shared by the target arc and the ego.
    % Later columns realize the directional incremental support recursion.
    radar = sensor.flow.radar.p;
    correlation = abs(radar(1,2))/sqrt(radar(1,1)*radar(2,2));
    widths = struct('sizes',[2 6 1],'correlation',correlation);
    response = zeros(6,9);
    response(4:5,1:2) = o.rv*eye(2);
    response(6,9) = sensor.yawRateError;
    previousCorrection = zeros(2,0);
    leftYaw = [0 0];
    estimation = state.tau;
    distance = min(range,abs(o.x(1))+o.rx(1));
    speed = min(sensor.relativeSpeedMax,abs(o.x(2))+o.rx(2));
    centers = t.center+data.time*o.v;
    for i = 1:m
        model = models{i};
        step = steps{i};
        time = data.time(i);
        step.estimation = estimation;
        step.distance = distance;
        step.relativeSpeed = speed;
        step.kernel = t.kernel(:,i:i+1);
        step.target = centers(i);
        step.velocity = t.velocity(i);
        step.arcMargin = t.kernelLoss(i);
        step.targetMap = localTargetError(t,i,time,o);
        relative = response;
        relative(1:2,1:9) = relative(1:2,1:9)-step.targetMap;

        % Project the physical error before adding the current readout.
        % The common target and ego tangent must be combined before support.
        target = [real(centers(i));imag(centers(i));t.yaw(i);zeros(4,1);data.shapes(:,2)];
        [~,gradient] = predictiveSafetyGeometry.rectangleClearanceNumeric( ...
            reference(1:3,i),target,data.shapes(:,1));
        axis = -gradient(1:2);
        if norm(axis)==0,axis = c.normal;end
        axis = axis/norm(axis);
        step.yaw = leftYaw;
        endpoints{i} = struct('relative',relative,'radarResponse',response(1:2,3:8), ...
            'widths',widths,'yaw',leftYaw,'z',z, ...
            'ref',reference(1:3,i),'target',target,'normal',axis);

        % No first correction. Subsequent measurements only affect the
        % physical state through Gamma*K. Keep the arc remainder once here.
        if i==1
            step.readout = [0;0;0;o.rv;o.rv;sensor.yawRateError];
            step.noise = zeros(6,1);
            step.radarRadii = zeros(2,1);
            step.velocityGate = o.rv;
            estimate = zeros(size(response));
        else
            [step.readout,step.noise,step.radarRadii] = localReadoutBounds( ...
                t,i,time,o,sensor,estimation,distance);
            step.velocityGate = step.noise(4)+correlation*step.radarRadii(2);
            % Separate non-radar disks from a single joint readout block.
            joint = zeros(6,4);
            joint([1 2 4 5],:) = diag(repelem(step.radarRadii,2));
            estimate = [relative,diag(step.noise),joint];
            widths.sizes = [widths.sizes 2 1 2 1 4];
            response(:,end+1:size(estimate,2)) = 0;
        end
        correction = step.gain*estimate;
        previousCorrection(:,end+1:size(correction,2)) = 0;
        step.margin = predictiveSafetyGeometry.tubeSupport(correction,widths);
        step.slewMargin = predictiveSafetyGeometry.tubeSupport(correction-previousCorrection,widths);
        step.tracking = norm(predictiveSafetyGeometry.tubeSupport(chol(step.metric)*estimate,widths));
        previousCorrection = correction;
        input = zeros(2,n+1);
        input(:,2*i:2*i+1) = eye(2);
        [step.monitor,step.room] = localTubeMonitor(model,step,o,sensor,range,cfg, ...
            response,correction,widths,i<m,time);
        rows = [input;-input;input-previous;previous-input;step.monitor*[z;input]];
        transition = rate-step.slewMargin;
        limits = [min(hi,model.hi)-step.margin;-max(lo,model.lo)-step.margin; ...
            transition;transition;step.room];
        hard{i} = [rows(:,1)-limits,rows(:,2:end)];
        previous = input;
        previousMargin = step.margin;
        z = step.phi*z+step.gamma*input;
        z(:,1) = z(:,1)+step.bias;
        response = [step.phi*response+step.gamma*correction,diag(step.error)];
        widths.sizes = [widths.sizes ones(1,6)];

        % Only completed, monitored holds can supply another feedback fix.
        step.observerSupply = 0;
        step.relativeAcceleration = sensor.flow.lc+norm(model.acceleration);
        if i<m
            step.relativeAcceleration = min(step.relativeAcceleration, ...
                sensor.flow.lc+sensor.imuAccelerationMax+sensor.accelerationError);
            distance = min(range,distance+h*speed+h^2*step.relativeAcceleration/2);
            speed = min(sensor.relativeSpeedMax,speed+h*step.relativeAcceleration);
            [estimation,step.observerSupply] = nrmmContinuousObserver.forecastStorage( ...
                sensor,estimation,distance,speed,step.relativeAcceleration);
            nextYaw = reference(3,i+1)+[-1 1]*options.stateWidth(1);
            ranges = [model.region(1,:);nextYaw;leftYaw+h*model.region(4,:)];
            leftYaw = [max(ranges(:,1)),min(ranges(:,2))];
            if leftYaw(1)>leftYaw(2),return;end
        end
        steps{i} = rmfield(step,{'flow','growth'});
    end

    % Hard swept separation and state box, including the last feedback
    % correction in the transition to neutral.
    target = [real(centers(end));imag(centers(end))];
    relative = -response(1:2,:);
    relative(:,1:9) = relative(:,1:9)+localTargetError(t,m+1,data.time(end),o);
    if m>0
        % The last endpoint must satisfy the final region, yaw flow and terminal box.
        yawRows = [model.region(1,:);leftYaw+h*model.region(4,:);domain(1,:)];
        finalYaw = [max(yawRows(:,1)) min(yawRows(:,2))];
        if finalYaw(1)>finalYaw(2),return;end
        entryPose = [target;t.yaw(end);zeros(4,1);data.shapes(:,2)];
        [~,grad] = predictiveSafetyGeometry.rectangleClearanceNumeric(reference(1:3,end),entryPose,data.shapes(:,1));
        axis = -grad(1:2);
        if norm(axis)==0,axis=c.normal;end
        last = response;
        last(1:2,:) = -relative;
        endpoints{end} = struct('relative',last,'radarResponse',response(1:2,3:8), ...
            'widths',widths,'yaw',finalYaw,'z',z, ...
            'ref',reference(1:3,end),'target',entryPose,'normal',axis/norm(axis));
        radii = vecnorm(data.shapes(1:2,:)+abs(data.shapes(3:4,:)));
        curvature = max(abs(t.curvature));
        yawAcceleration = curvature*max(abs(t.acceleration));
        for i = 1:m
            model = models{i};
            yawRate = max(abs(model.region(4,:)));
            maxSpeed = max(t.speed(2,i:i+1));
            terms = [steps{i}.relativeAcceleration, ...
                radii(1)*hypot(model.speed(6),yawRate^2), ...
                radii(2)*hypot(yawAcceleration,(curvature*maxSpeed)^2)];
            step = steps{i};
            [rows,w] = localHoldRows(endpoints{i},endpoints{i+1},i,t, ...
                data.shapes,state,d,[1;data.guide(:)]);
            step.accelerationTerms = terms;
            step.interpolation = sum(terms)*h^2/8;
            step.normal = w.normal;
            step.targetBound = w.targetBound;
            step.padding = w.padding;
            step.yawSlope = w.yawSlope;
            step.clearanceMargin = w.clearanceMargin;
            step.sharedMargin = w.sharedMargin;
            step.usedPrior = w.usedPrior;
            rows(:,1) = rows(:,1)+step.interpolation;
            deficit(2*i-1:2*i,:) = rows;
            steps{i} = step;
        end
    end
    terminal = localTerminalWitness(data,o,centers,response,widths,z*[1;data.guide(:)],cfg,d);
    if isempty(terminal),return;end
    terminal.metric = q;
    terminal.input = zeros(2,1);
    terminal.domain = domain;
    terminal.radius = predictiveSafetyGeometry.tubeSupport(response(3:6,:),widths);
    entry = terminal.faces*z(1:2,:)+terminal.gamma*z(4,:);
    room = terminal.faces*terminal.target-terminal.bound-terminal.offset-terminal.padding;
    rows = [z(3:6,:);-z(3:6,:);entry;previous;-previous];
    limits = [domain(:,2)-terminal.radius;-domain(:,1)-terminal.radius;room; ...
        rate-previousMargin;rate-previousMargin];
    hard{end} = [rows(:,1)-limits,rows(:,2:end)];
    hard = vertcat(hard{:});
    hard = hard(hard(:,1)~=-Inf,:);
    assert(all(isfinite([hard;deficit]),'all'),'tubePcbf:bounds','Nonfinite prediction row.');
    p = struct('initial',data.initial,'steps',[steps{:}],'times',state.time+data.time, ...
        'design',d,'hard',hard(:,2:end),'limit',-hard(:,1), ...
        'deficit',deficit,'blocks',widths,'terminal',terminal);
end

function best = localTerminalWitness(data,o,centers,response,widths,guide,cfg,d)
    % Compare complete witnesses at the guide only. A negative guide margin
    % does not preclude a feasible optimized maneuver in the selected region.
    best = [];
    c = data.contract;
    roll = terminalSafeSet.rollingBounds(c.terminalDomain,c.parameterRadius,cfg);
    if isempty(roll),return;end
    t = data.target;
    score = -Inf;
    anchors = unique([1 numel(centers)]);
    if isfield(c,'terminalAnchor'),anchors = c.terminalAnchor+1;end
    if all(t.curvature==0),anchors = numel(centers);end
    for i = anchors
        target = [real(centers(i));imag(centers(i))];
        entry = target-guide(1:2);
        regions = terminalSafeSet.collisionCone(t,i,o.sideslip,data.shapes(:,2), ...
            d,entry,roll,guide(4));
        relative = response(1:2,:);
        relative(:,1:9) = relative(:,1:9)-localTargetError(t,i,data.time(i),o);
        for j = 1:numel(regions)
            r = regions{j};
            if r.kind=="disk"
                projection = project(r.faces);
                [r.faces,r.bound] = terminalSafeSet.coneChords(r.disk,r.faces,projection);
            end
            [projection,offset,gamma,adverse,padding] = project(r.faces);
            slack = projection-r.bound;
            if r.kind=="ray" || r.kind=="exterior"
                % Each separating normal suffices alone. A lens or line
                % requires all its faces at the same anchor and side.
                [slack,index] = max(slack);
            else
                index = 1:numel(slack);
                slack = min(slack);
            end
            if isfinite(slack) && slack>score
                score = slack;
                best = r;
                best.faces = r.faces(index,:);
                best.bound = r.bound(index);
                best.roll = roll;
                best.target = target;
                best.offset = offset(index);
                best.gamma = gamma(index);
                best.padding = padding(index);
                best.adverse = adverse(index,:);
                best.kernelLoss = t.kernelLoss(i);
                best.anchorTime = data.observer.time+data.time(i);
            end
        end
    end

    function [projection,offset,gamma,adverse,padding] = project(faces)
        [offset,gamma] = terminalSafeSet.rollingSupport(roll,data.shapes(:,1),faces);
        % Infinite travel excludes only faces with forward exposure.
        invalid = ~isfinite(gamma);
        gamma(invalid) = 0;
        adverse = faces*relative+gamma*response(4,:);
        padding = t.kernelLoss(i)+predictiveSafetyGeometry.adverseSupport(adverse,widths,data.observer);
        projection = faces*entry-offset-gamma*guide(4)-padding;
        projection(invalid) = -Inf;
    end
end

function map = localTargetError(t,i,time,o)
    % Initial velocity and radar errors in the same frozen coordinates.
    l = t.kernel(:,i).'*chol(o.p,'lower');
    radar = kron(real(l),eye(2))+kron(imag(l),[0 -1;1 0]);
    map = [time*o.rv*eye(2),radar,zeros(2,1)];
end

function [width,noise,radar] = localReadoutBounds(t,i,time,o,sensor,estimation,distance)
    angle = time*sensor.yawRateError;
    chord = min(2,angle);
    radar = sqrt(estimation*diag(sensor.flow.radar.p(1:2,1:2)));
    position = chord*distance+t.kernelLoss(i);
    velocity = t.velocityRadius(i)+chord*t.speed(2,i);
    noise = [position;position;angle;velocity;velocity;sensor.yawRateError];
    width = noise+[radar(1);radar(1);0;radar(2);radar(2);0];
    width(1:2) = width(1:2)+t.observerRadius(i)+time*o.rv;
end

function step = localHold(model,cfg)
    count = max(8,cfg.outputFeedback.validationSubsteps);
    dt = cfg.controller.sampleTime/count;
    a = model.a;
    comparison = abs(a)-diag(abs(diag(a)))+diag(diag(a));
    flow = expm(dt*[a model.b model.bias;zeros(3,9)]);
    growth = expm(dt*[comparison model.noise;zeros(1,7)]);
    nominal = flow^count;
    envelope = growth^count;
    step = struct('phi',nominal(1:6,1:6),'gamma',nominal(1:6,7:8), ...
        'bias',nominal(1:6,9),'error',max(0,envelope(1:6,end)), ...
        'flow',flow,'growth',growth);
end

function [model,next] = localTubeField(reference,guide,options,contract,cfg)
    % Static affine arithmetic on one operating box. No ODE set iteration.
    % The first six symbols are the four ego coordinates and two commands.
    widths = options.stateWidth;
    center = reference(3:6);
    assert(terminalSafeSet.admissibleSlab([0;0;center-widths],[0;0;center+widths],cfg), ...
        'tubePcbf:region','Reference region exceeds the rolling or sideslip domain.');
    model.lo = max(guide-options.inputWidth,[-cfg.outputFeedback.steeringMaximum;-1]);
    model.hi = min(guide+options.inputWidth,[cfg.outputFeedback.steeringMaximum;1]);
    u = (model.lo+model.hi)/2;
    half = (model.hi-model.lo)/2;
    assert(all(half>0),'tubePcbf:region','Empty command region.');
    symbols = diag([widths;half;contract.parameterRadius]);
    x = nrmmSet([zeros(2,1);center],[zeros(2,10);symbols(1:4,:)]);
    command = nrmmSet(u,symbols(5:6,:));
    params = nrmmSet(zeros(4,1),symbols(7:10,:));
    [f,acc] = nrmmJointEnclosure(x,command,params,cfg);
    map = f.generator(:,1:6)./[widths;half].';
    model.a = [zeros(6,2) map(:,1:4)];
    model.b = map(:,5:6);
    model.bias = f.center-map*[center;u];
    model.noise = sum(abs(f.generator(:,7:end)),2)+f.remainder;
    model.acceleration = abs(acc.center)+radius(acc);
    model.speed = abs(f.center)+radius(f);
    model.imuMap = acc.generator(:,1:6)./[widths;half].';
    model.imuBias = acc.center-model.imuMap*[center;u];
    model.imuError = sum(abs(acc.generator(:,7:end)),2)+acc.remainder;
    model.region = [center-widths,center+widths];
    next = nonlinearBicycleModel.fialaSample(reference,guide,cfg);
end

function [monitor,room] = localTubeMonitor(model,step,o,sensor,range,cfg,s,u,widths,needsFix,start)
    % Check relative position and relative speed with the target arc.
    % Each left mesh point has a reserve up to the next point.
    count = max(8,cfg.outputFeedback.validationSubsteps);
    dt = cfg.controller.sampleTime/count;
    time = start+dt*(0:count-1);
    [center,radius,~,~,speed,speedRadius] = predictiveSafetyGeometry.arcDisk(o,time);
    center = center+time*o.v;
    radius = radius+time*o.rv;
    signs = [1 1;1 -1;-1 1;-1 -1];
    rows = [-signs zeros(4,4);-signs*model.a(1:2,:);zeros(8,2) [eye(4);-eye(4)]];
    direct = [zeros(4,2);-signs*model.b(1:2,:);zeros(8,2)];
    limits = [repmat(range,4,1);(sensor.relativeSpeedMax+signs*model.bias(1:2) ...
        -abs(signs)*model.noise(1:2));model.region(:,2);-model.region(:,1)];
    rates = [repmat(2*sensor.relativeSpeedMax,4,1); ...
        repmat(2*sensor.flow.lc+sum(model.acceleration),4,1);repmat(model.speed(3:6),2,1)];
    if needsFix
        imu = signs*model.imuMap;
        rows = [rows;zeros(4,2),imu(:,1:4)];
        direct = [direct;imu(:,5:6)];
        limits = [limits;(sensor.imuAccelerationMax-sensor.accelerationError ...
            -signs*model.imuBias-abs(signs)*model.imuError)];
        rates = [rates;abs(imu(:,1:4))*model.speed(3:6)];
    end
    bounds = repmat(limits-rates*dt-1e-9,1,count);
    bounds(1:4,:) = bounds(1:4,:)-signs*[real(center);imag(center)]-sqrt(2)*radius;
    bounds(5:8,:) = bounds(5:8,:)-signs*[real(speed);imag(speed)]-sqrt(2)*speedRadius;
    monitor = zeros(numel(bounds),8);
    room = zeros(size(monitor,1),1);
    nominal = eye(9);
    envelope = eye(7);
    for j = 1:count
        hard = rows*nominal(1:6,:);
        hard(:,7:8) = hard(:,7:8)+direct;
        idx = (j-1)*numel(limits)+(1:numel(limits));
        monitor(idx,:) = hard(:,1:8);
        margin = predictiveSafetyGeometry.tubeSupport(hard(:,1:8)*[s;u],widths);
        room(idx) = bounds(:,j)-hard(:,9)-margin-abs(rows)*max(0,envelope(1:6,end));
        nominal = step.flow*nominal;
        envelope = step.growth*envelope;
    end
end

function [rows,w] = localHoldRows(left,right,i,t,shapes,state,d,seed)
    % Compare common directions at the guide before fixing the affine rows.
    hull = predictiveSafetyGeometry.commonNormal([left.ref right.ref], ...
        [left.target(1:3) right.target(1:3)],shapes);
    axes = [left.normal right.normal hull];
    best = -Inf;
    for n = unique(axes.','rows','stable').'
        [a,l] = endpoint(left,i,n,t,shapes,state,d);
        [b,r] = endpoint(right,i+1,n,t,shapes,state,d);
        score = min(d-[a;b]*seed);
        if score>best
            best = score;
            rows = [a;b];
            w = struct('normal',n,'targetBound',[l.targetBound r.targetBound], ...
                'usedPrior',[l.usedPrior r.usedPrior], ...
                'padding',[l.padding r.padding],'yawSlope',[l.yawSlope r.yawSlope], ...
                'clearanceMargin',[l.clearanceMargin r.clearanceMargin], ...
                'sharedMargin',[l.sharedMargin r.sharedMargin]);
        end
    end
end

function [row,w] = endpoint(q,i,n,t,shapes,state,d)
    target = predictiveSafetyGeometry.rotationSupport(shapes(:,2),t.yaw(i),t.yawRadius(i),-n.');
    [pad,slope,intercept] = predictiveSafetyGeometry.nodePadding(n.'*q.relative(1:2,:), ...
        q.relative(3,:),q.yaw,shapes(:,1),n.',q.ref(3),q.widths,state);
    direction = [n.' slope 0 0 0];
    w.targetBound = n.'*q.target(1:2)-target;
    w.padding = pad+t.kernelLoss(i);
    w.usedPrior = false;
    if isfield(t,'prior')
        % The previous disk bounds target position minus the new ego
        % tangent. Keep the tangent error and all radar feedback effects,
        % removing only the direct fresh target projection.
        prior = t.prior;
        axis = complex(n(1),n(2));
        angleLimit = min(pi,abs(angle(conj(axis)*prior.center(i)))+prior.angleRadius);
        bound = abs(prior.center(i))*cos(angleLimit)+real(conj(axis)*t.tangent(i))-target;
        response = q.relative;
        response(1:2,3:8) = q.radarResponse;
        padding = intercept+prior.radius(i)+ ...
            predictiveSafetyGeometry.adverseSupport(direction*response,q.widths,state);
        % The same yaw slope and physical chord correction serve both rows.
        if bound-padding>w.targetBound-w.padding
            w.targetBound = bound;
            w.padding = padding;
            w.usedPrior = true;
            q.relative = response;
        end
    end
    w.yawSlope = slope;
    w.clearanceMargin = w.padding-intercept;
    w.sharedMargin = predictiveSafetyGeometry.adverseSupport( ...
        direction*q.relative(:,1:9),q.widths.sizes(1:3),state);
    row = direction*q.z;
    row(1) = row(1)+d-w.targetBound+w.padding;
end

function result = localRetainedStep(request)
    % Fixed geometry and tube through an absolute handoff. This entry
    % accepts a covered readout and observer snapshot in common axes.
    state = request.previousState;
    if isempty(state)
        c = request.design;
        validateattributes(request.held,{'double'},{'real','size',[2 1],'finite'});
        assert(c.target>=c.floor && c.floor>0 && isvector(request.normals) && numel(request.normals)==c.steps+1 && ...
            all(abs(abs(request.normals)-1)<1e-12),'retainedPcbf:design','Invalid floor or directions.');
        state = struct('design',c,'tube',predictiveSafetyGeometry.fixedTube(c), ...
            'normal',request.normals(:),'index',1,'bound',c.target-c.floor, ...
            'held',request.held,'position',-inf(4,c.steps),'velocity',-inf(4,c.steps), ...
            'terminal',-Inf,'pair',-inf(c.steps,2),'lines',{cell(c.steps,1)});
    end
    c = state.design;
    tube = state.tube;
    k = state.index;
    assert(request.index==k && isequal(request.held,state.held), ...
        'retainedPcbf:prefix','Require the expected node and applied command.');
    if k>c.steps
        % The last optimization certified the transition to zero and the
        % complete coast. No fresh measurement or solve is needed.
        state.held = zeros(2,1);
        state.index = k+1;
        result = struct('admitted',true,'command',state.held,'state',state, ...
            'info',struct('status',"neutral",'bound',0));
        return
    end
    validateattributes(request.proposal,{'double'},{'real','size',[2 1],'finite'});
    n = state.normal;
    directions = [n;1;-1;1i;-1i];
    readout = request.readout;
    validateattributes(readout,{'double'},{'real','size',[6 1],'finite'});
    f = retainedMotionObserver.project(request.observer,readout,directions,(0:c.steps-k+1)*c.h,c);
    if k==1
        % The numerical experiment assumes a straight target with zero
        % sideslip. Freeze the entire course interval from admission.
        assert(abs(f.speedCenter(1))>f.speedRadius(1),'retainedPcbf:course','Unresolved course.');
        course = angle(f.speedCenter(1));
        spread = asin(f.speedRadius(1)/abs(f.speedCenter(1)));
        assert(abs(angle(n(end)*exp(-1i*course)))+spread<=pi/2, ...
            'retainedPcbf:course','The terminal face must cover every target course.');
        cfg = c.cfg;
        ego = [cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset(:)];
        target = [cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
        faces = [real(n) imag(n)];
        width = predictiveSafetyGeometry.rotationSupport(target,course,spread,-faces);
        state.footprint = width(1:end-1)+predictiveSafetyGeometry.rotationSupport( ...
            ego,0,c.stateWidth(1),faces(1:end-1,:));
        [offset,gamma] = terminalSafeSet.rollingSupport(tube.roll,ego,faces(end,:));
        assert(isfinite(gamma),'retainedPcbf:travel','Unbounded forward exposure.');
        state.face = [faces(end,:) 0 gamma 0 0];
        state.cost = c.target+width(end)+offset+gamma*2*tube.roll.speed*sin(c.stateWidth(1)/2);
    end

    % Keep pointwise projections for sensing, terminal entry and the
    % physical chord. Only complete lines enter the refined envelope.
    state.position(:,k:end) = max(state.position(:,k:end),f.position(end-3:end,1:end-1));
    state.velocity(:,k:end) = max(state.velocity(:,k:end),f.velocity(end-3:end,1:end-1));
    state.terminal = max(state.terminal,f.position(c.steps+1,end));
    for i=k:c.steps
        j = i-k+1;
        pair = f.position(i,j:j+1);
        state.pair(i,:) = max(state.pair(i,:),pair);
        a = abs([real(n(i)) imag(n(i))])*tube.acceleration;
        physical = state.pair(i,:)-(c.targetAcceleration+a)*c.h^2/8;
        refined = pair-max(0,f.acceleration(i)+a-f.curvature(j))*c.h^2/8;
        [state.knots{i},state.lines{i}] = predictiveSafetyGeometry.certificateEnvelope( ...
            [state.lines{i};physical;refined]);
    end
    [plan,info] = localRetainedProgram(state,readout,request.proposal);
    result = struct('admitted',~isempty(plan),'info',info,'command',[],'state',[]);
    if isempty(plan),return;end
    state.held = plan.input;
    state.seed = [plan.nominal(:,2);reshape(plan.controls(:,2:end),[],1)];
    state.index = k+1;
    state.bound = plan.nextBound;
    result.command = state.held;
    result.state = state;
    result.plan = plan;
end

function [plan,info] = localRetainedProgram(state,readout,proposal)
    c = state.design;
    tube = state.tube;
    k = state.index;
    m = c.steps-k+1;
    % Homogeneous affine maps in [z_k; nominal inputs; 1].
    basis = eye(6+2*m+1);
    z = basis(1:6,:);
    one = basis(end,:);
    n = state.normal;
    y = tube.faces*readout+abs(tube.faces)*c.readout;
    if k>1,y = min(y,tube.faces*state.seed(1:6)+tube.room);end
    hard = cell(m+2,1);
    hard{1} = (y-tube.room)*one-tube.faces*z;
    previous = state.held*one;
    margin = c.h*c.slew-tube.correction;
    input = basis(7:8,:)+tube.gain*(readout*one-z);
    sensing = [1 0;-1 0;0 1;0 -1];
    range = (c.range-c.h*c.relativeSpeed)/sqrt(2);
    speed = (c.relativeSpeed-c.h*(c.targetAcceleration+c.egoAcceleration))/sqrt(2);
    deficit = cell(m,1);
    for j=1:m
        i = k+j-1;
        u = basis(2*j+(5:6),:);
        rows = [tube.guard*[z;u;one];u-tube.input*one;u-previous];
        room = [tube.limit;c.inputWidth-tube.correction;margin];
        limits = [state.position(:,i)+range-abs(sensing)*tube.radius(1:2); ...
            state.velocity(:,i)+speed-abs(sensing)*tube.radius(4:5)];
        hard{j+1} = [rows-room*one;-rows-room*one; ...
            [sensing*z(1:2,:);sensing*z(4:5,:)]-limits*one];
        previous = u;
        margin = c.h*c.slew-2*tube.correction;
        next = tube.map*[z;u;one];
        knots = state.knots{i};
        lambda = knots(:,1);
        axis = [real(n(i)) imag(n(i))];
        ego = [axis*z(1:2,:);axis*next(1:2,:)];
        constant = c.target+state.footprint(i)+abs(axis)*tube.radius(1:2);
        weight = (c.steps-i+1-lambda)/c.steps;
        deficit{j} = [[1-lambda lambda]*ego+(constant-knots(:,2))*one weight];
        z = next;
    end
    rows = [z(3:6,:)-tube.center*one;previous];
    room = [c.stateWidth-tube.radius(3:6);c.h*c.slew-tube.correction];
    terminal = state.cost+abs(state.face)*tube.radius-state.terminal;
    hard{end} = [rows-room*one;-rows-room*one;state.face*z+terminal*one];
    hard = vertcat(hard{:});
    firstCount = size(deficit{1},1);
    deficit = vertcat(deficit{:});
    weight = deficit(:,end);
    rows = [hard;deficit(:,1:end-1)];
    a = rows(:,1:end-1);
    b = -rows(:,end);
    w = [zeros(size(hard,1),1);weight];
    plan = [];
    info = struct('status',"admission",'shiftResidual',NaN,'shiftScore',NaN);
    cap = state.bound;
    seed = [readout;repmat(tube.input,m,1)];
    if k==1 && cap>0
        % An admission LP is needed only for a positive reserve.
        options = optimoptions('linprog','Display','none','ConstraintTolerance',1e-10);
        [point,~,flag] = linprog([zeros(size(seed));1],[a -w],b,[],[], ...
            [-inf(size(seed));0],[inf(size(seed));cap],options);
        info.lpFlag = flag;
        if flag<=0,return;end
        seed = point(1:end-1);
        cap = min(cap,point(end)+c.resolution);
    elseif k>1
        seed = state.seed;
        [valid,info.shiftResidual,info.shiftScore] = check(seed);
        assert(valid, ...
            'retainedPcbf:shift','Shifted plan violates updated rows.');
    end
    map = input(:,1:end-1);
    scale = diag([1/c.cfg.outputFeedback.steeringMaximum 1]);
    cost = scale*map;
    offset = scale*(input(:,end)-proposal);
    options = optimoptions('quadprog','Display','none','Algorithm','active-set', ...
        'ConstraintTolerance',1e-11,'OptimalityTolerance',1e-11,'MaxIterations',c.qpIterations);
    [v,~,flag] = quadprog(cost.'*cost,cost.'*offset,a,b+w*cap,[],[],[],[],seed,options);
    info.qpFlag = flag;
    % The performance solve is optional for safety. Use the LP point or
    % shifted policy only if it passes the updated rows and score budget.
    info.status = "numericallyFeasible";
    valid = false;
    if flag>0
        [valid,info.residual,selected] = check(v);
    end
    if ~valid
        v = seed;
        [valid,info.residual,selected] = check(v);
        if ~valid
            info.status = "unverified";
            return
        end
        info.status = "retained";
    end
    info.bound = cap;
    controls = reshape(v(7:end),2,[]);
    nominal = v(1:6);
    for j=1:m
        nominal(:,j+1) = tube.map*[nominal(:,j);controls(:,j);1];
    end
    plan = struct('nominal',nominal,'controls',controls,'input',input*[v;1], ...
        'score',selected,'nextBound',score(v,firstCount),'lambda',state.knots{k}(:,1), ...
        'certificate',c.target-deficit(1:firstCount,1:end-1)*[v;1], ...
        'terminalGap',c.target-terminal-state.face*nominal(:,end));

    function [valid,residual,value] = check(vector)
        residual = max(a*vector-b-w*cap);
        value = score(vector,0);
        valid = all(isfinite(vector)) && residual<=c.resolution && value<=cap+c.resolution;
    end

    function value = score(vector,skip)
        positive = find(weight>0 & (1:numel(weight)).'>skip);
        value = max([0;deficit(positive,1:end-1)*[vector;1]./weight(positive)]);
    end
end
