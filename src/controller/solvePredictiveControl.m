function [result,diagnostics,problem] = solvePredictiveControl(interface,request)
%solvePredictiveControl Raw-sensor PCBF with CasADi/IPOPT.
% One peak LP per trial. Compare verified plans by remaining horizon times peak
% plus the separation penalty. Use tracking only to break ties.
    assert(nargin==2 && (ischar(interface) || isstring(interface)) && isequal(string(interface),"outputFeedback"), ...
        'collisionAvoidanceController:invalidSolverInterface','Expected the outputFeedback interface.');
    if ~isfield(request,'callTimer'),request.callTimer=tic;end
    cfg=collisionAvoidanceControllerConfig(request.cfg);
    diagnostics=[];problem=[];
    assert(ismember(string(request.operation),["step","prepareStep"]), ...
        'collisionAvoidanceController:invalidAction','Expected a raw sensor step.');
    assert(isempty(request.previousState) || (isfield(request.previousState,'kind') && ...
        isequal(request.previousState.kind,"tubePcbf-v4")), ...
        'ellipsoidPcbf:continuation','Expected a retained node certificate. Start a new plan after a format change.');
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
        if i<count,x=nonlinearBicycleModel.sample(x,prior,cfg);end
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
        assert(previous.kind=="tubePcbf-v4" && isequaln(compatible,cfg) && ...
            isequaln(request.reference,previous.reference) && ~isfield(block,'ellipsoidPrior') && ...
            isequal(previous.appliedInput,block.heldInput) && abs(block.time-lastTime-h)<1e-10, ...
            'ellipsoidPcbf:continuation','The stored certificate does not match this interval.');
        contract = previous.contract;
        observer = previous.observer;
        plan = previous.storedPlan;
        checked = plan.originalInputs(:,plan.first:end);
        expected = plan.terminal.input;
        if ~isempty(checked),expected = checked(:,1);end
        assert(isequal(checked,plan.inputs) && plan.terminal.valid && ...
            isequal(size(plan.shortfall),[size(plan.originalInputs,2) 1]) && ...
            all(isfinite(plan.shortfall) & plan.shortfall>=0), ...
            'ellipsoidPcbf:continuation','Invalid stored tube or handoff.');
        consistent = plan.first>=1 && abs(plan.times(plan.first)-observer.time)<1e-9;
        if isfield(previous,'neutralTime'),consistent = isempty(plan.inputs);end
        assert(isequal(expected,block.heldInput) && consistent, ...
            'ellipsoidPcbf:continuation','Stored inputs and executed prefix disagree.');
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
                'peak',0,'nodeSeparationCertified',true,'nodeClearanceCertified',true, ...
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
        observer = onlineNrmmTrackingRuntime("ellipsoidStep",observer,frame);
        plan.first = plan.first+1;
        stored = plan;
        stored.inputs = plan.originalInputs(:,plan.first:end);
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
            [fresh,info.status] = localTubeSearch(data,cfg,request.callTimer,budget);
            if ~isempty(fresh) && (isempty(best) || (toc(request.callTimer)<budget && ...
                    predictiveSafetyGeometry.ellipsoidBetter(fresh,best,data.nominal,cfg)))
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
    margin = cfg.outputFeedback.clearanceMeters;
    score = predictiveSafetyGeometry.planScore(best,cfg);
    commands = best.inputs;
    if isempty(commands)
        commands = best.terminal.input;
        info.source = "terminal";
    end
    info.shortfallSum = total;
    info.remainingSteps = remaining;
    info.nodeSeparationCertified = peak<margin;
    info.nodeClearanceCertified = peak==0;
    info.peak = peak;
    info.pcbfValue = score;
    info.certificate = best;
    state = struct('kind',"tubePcbf-v4",'configuration',cfg,'contract',contract, ...
        'observer',observer,'storedPlan',best,'appliedInput',commands(:,1), ...
        'reference',request.reference,'pcbfValue',score);
    result = struct('command',commands(:,1),'inputs',commands,'state',state,'prediction',info);
end

function model = localTireContract(input,radius,cfg)
    tire = nonlinearBicycleModel.tireParameters(cfg);
    force = tire.longitudinalForceScale;
    ratio = abs(input(2));
    model = struct('mass',cfg.vehicle.m,'lf',cfg.vehicle.lf,'lr',cfg.vehicle.lr, ...
        'sideslip',cfg.model.sideslipMaximum,'steer',input(1), ...
        'minimum',max(cfg.model.scheduleSpeedFloor,cfg.model.kinematicSpeedRange(2)), ...
        'front',ratio*force(1)*(1+radius(3)), ...
        'capacity',sqrt(1-ratio^2)*force(2)*(1-radius(4)), ...
        'stiffness',tire.corneringStiffness(2)*(1-radius(2)));
end

function localCheckContract(c,cfg)
    required = {'steps','parameterRadius','terminalDomain','normal','observer','directionalHandoff'};
    assert(isstruct(c) && isscalar(c) && all(isfield(c,required)) && ...
        isempty(setdiff(fieldnames(c),[required {'tube'}])) && isfield(c.observer,'flow'), ...
        'tubePcbf:contract','Supply a continuous observer and the directional terminal contract only.');
    localTubeOptions(c);
    validateattributes(c.steps,{'double'},{'scalar','integer','nonnegative','<=',cfg.controller.maximumHorizonSteps});
    validateattributes(c.parameterRadius,{'double'},{'size',[4 1],'real','finite','nonnegative','<',1});
    validateattributes(c.terminalDomain,{'double'},{'size',[4 2],'real','finite'});
    validateattributes(c.normal,{'double'},{'size',[2 1],'real','finite'});
    a = c.directionalHandoff;
    validateattributes(a,{'double'},{'vector','numel',5,'real','finite'});
    assert(all(a([1:3 5])>=0) && a(5)<pi/2,'tubePcbf:contract','Invalid directional handoff.');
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
        x = nonlinearBicycleModel.sample(x,last,cfg);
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

function [best,status] = localTubeSearch(data,cfg,timer,budget)
    m = data.contract.steps;
    p = localTubeRows(data,localTubeOptions(data.contract),cfg);
    best = [];
    status = "terminal or operating bounds unavailable";
    if isempty(p),return;end
    seed = data.guide(:);
    best = localTubeCandidate(p,seed);
    if m==0
        status = "direct handoff";
        return
    end
    % Simple feasible witnesses can survive a failed solve or a flat objective.
    best = choose(best,data.nominal(:));
    status = "deadline";
    if toc(timer)>=budget,return;end
    n = 2*m;
    a = p.deficit(:,2:end);
    offset = p.deficit(:,1);
    rows = [p.hard zeros(size(p.hard,1),1);a -ones(m,1);zeros(1,n) -1];
    bound = [p.limit;-offset;0];
    initial = [seed;max([0;offset+a*seed])];
    [value,status] = localTubeOptimize(rows,bound,initial,timer,budget,cfg);
    if ~isempty(value)
        best = choose(best,value(1:n));
    end
    if ~isempty(best),best.programSizes = n+1;end

    function selected = choose(selected,v)
        trial = localTubeCandidate(p,v);
        if ~isempty(trial) && (isempty(selected) || ...
                predictiveSafetyGeometry.ellipsoidBetter(trial,selected,data.nominal,cfg))
            selected = trial;
        end
    end
end

function [value,status] = localTubeOptimize(rows,bound,initial,timer,budget,cfg)
    % IPOPT is used on an affine epigraph LP. Replay ignores solver slacks.
    value = [];
    status = "deadline";
    if toc(timer)>=budget,return;end
    v = casadi.SX.sym('tube',numel(initial),1);
    objective = v(end);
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
    signed = zeros(numel(p.steps),1);
    for i = 1:numel(p.steps)
        step = p.steps(i);
        if any(~(step.monitor*[nominal(:,i);controls(:,i)]<=step.room)),return;end
        signed(i) = p.design-step.targetBound+step.padding+step.yawSlope*nominal(5,i) ...
            +step.normal.'*nominal(1:2,i);
        nominal(:,i+1) = step.phi*nominal(:,i)+step.gamma*controls(:,i)+step.bias;
    end
    if any(~isfinite(nominal),'all') || any(~isfinite(signed)),return;end
    term = p.terminal;
    final = nominal(:,end);
    entry = term.target-final(1:2);
    term.gap = term.referenceGap-max(term.faces*(entry-term.reference)+term.padding);
    term.valid = term.gap>=p.design && all(final(5:8)-term.radius>=term.domain(:,1) & ...
        final(5:8)+term.radius<=term.domain(:,2));
    if ~term.valid,return;end
    plan = struct('times',p.times,'first',1,'originalInputs',controls,'inputs',controls, ...
        'nominal',nominal,'shortfall',max(0,signed),'terminal',term,'tube',p, ...
        'scope',"Control nodes only. Conditional on model and sensor bounds. Rounding unverified.");
end

function p = localTubeRows(data,options,cfg)
    % Ego state [extra displacement (m), velocity change (m/s), yaw (rad),
    % body velocity (m/s), yaw rate (rad/s)]. Column one is the affine offset.
    p = [];
    state = data.observer;
    o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
    c = data.contract;
    m = c.steps;
    n = 2*m;
    h = cfg.controller.sampleTime;
    d = cfg.outputFeedback.clearanceMeters;
    sensor = state.cfg;
    range = min(sensor.rangeMax,cfg.collision.encounterRangeMeters);
    initial = [zeros(4,1);data.initial(3:6)];
    z = [initial zeros(8,n)];
    response = [zeros(5,3);diag([o.rv o.rv sensor.yawRateError])];
    widths = [2 1];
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
    hard = cell(m+1,1);
    deficit = zeros(m,n+1);
    steps = cell(1,m);
    previous = [data.previous zeros(2,n)];
    reference = data.initial;
    leftYaw = [0 0];
    for i = 1:m
        input = zeros(2,n+1);
        input(:,2*i:2*i+1) = eye(2);
        [model,next] = localTubeField(reference,data.guide(:,i),options,c,cfg);
        [monitor,room,step] = localTubeMonitor(model,o,sensor,range,cfg,response,widths,i<m,data.time(i));
        rows = [input;-input;input-previous;previous-input;monitor*[z;input]];
        limits = [min(hi,model.hi);-max(lo,model.lo);rate;rate;room];
        hard{i} = [rows(:,1)-limits,rows(:,2:end)];
        previous = input;

        % Freeze the normal on the guide, then eliminate the target.
        center = t.center(i)+data.time(i)*o.v;
        target = [real(center);imag(center);t.yaw(i);zeros(4,1);data.shapes(:,2)];
        [~,gradient] = predictiveSafetyGeometry.rectangleClearanceNumeric( ...
            reference(1:3),target,data.shapes(:,1));
        axis = -gradient(1:2);
        if norm(axis)==0,axis = c.normal;end
        axis = axis/norm(axis);
        targetSupport = predictiveSafetyGeometry.rotationSupport(data.shapes(:,2), ...
            t.yaw(i),t.yawRadius(i),-axis.');
        step.kernel = t.kernel(:,i).';
        step.targetBound = axis.'*[real(t.center(i));imag(t.center(i))]-t.radius(i)-targetSupport;
        [padding,slope] = predictiveSafetyGeometry.nodePadding(axis.'*response(1:2,:), ...
            response(5,:),leftYaw,data.shapes(:,1),axis.',reference(3),widths,state);
        deficit(i,:) = axis.'*z(1:2,:)+slope*z(5,:);
        deficit(i,1) = deficit(i,1)+d-step.targetBound+padding;
        step.normal = axis;
        step.yaw = leftYaw;
        step.yawSlope = slope;
        step.padding = padding;
        step.monitor = monitor;
        step.room = room;
        steps{i} = step;
        z = step.phi*z+step.gamma*input;
        z(:,1) = z(:,1)+step.bias;
        response = [step.phi*response,diag(step.error)];
        widths = [widths ones(1,8)];
        if i<m
            nextYaw = next(3)+[-1 1]*options.stateWidth(1);
            ranges = [model.region(1,:);nextYaw;leftYaw+h*model.region(4,:)];
            leftYaw = [max(ranges(:,1)),min(ranges(:,2))];
            if leftYaw(1)>leftYaw(2),return;end
        end
        reference = next;
    end

    % Translate the reference swept sets by the uncertain relative entry error.
    target = [real(t.center(end));imag(t.center(end))];
    reference = target-z(1:2,:)*[1;data.guide(:)];
    gap = terminalSafeSet.sweptGap(t,data.shapes,c,complex(reference(1),reference(2)));
    if ~isfinite(gap) || gap<d,return;end
    faces = [1 1;1 -1;-1 1;-1 -1];
    padding = sqrt(2)*t.radius(end)+predictiveSafetyGeometry.tubeSupport(-faces*response(1:2,:),widths);
    radius = predictiveSafetyGeometry.tubeSupport(response(5:8,:),widths);
    entry = -faces*z(1:2,:);
    entry(:,1) = entry(:,1)+faces*target;
    rows = [z(5:8,:);-z(5:8,:);entry;entry;previous;-previous];
    limits = [domain(:,2)-radius;-domain(:,1)-radius;gap-d+faces*reference-padding; ...
        c.directionalHandoff(3)-padding;rate;rate];
    hard{end} = [rows(:,1)-limits,rows(:,2:end)];
    hard = vertcat(hard{:});
    hard = hard(hard(:,1)~=-Inf,:);
    assert(all(isfinite([hard;deficit]),'all'),'tubePcbf:bounds','Nonfinite prediction row.');
    terminal = struct('faces',faces,'domain',domain,'radius',radius,'padding',padding, ...
        'reference',reference,'target',target,'referenceGap',gap, ...
        'input',zeros(2,1),'directionalHandoff',c.directionalHandoff);
    p = struct('initial',initial,'steps',[steps{:}],'times',state.time+data.time,'design',d, ...
        'hard',hard(:,2:end),'limit',-hard(:,1),'deficit',deficit,'widths',widths,'terminal',terminal);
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
    cf = cos(x(3));
    sf = sin(x(3));
    field = [cf*acc(1)-sf*acc(2);sf*acc(1)+cf*acc(2);f(3:6)];
    % Component-wise residual covers all parameter and nonlinear symbols.
    map = field.generator(:,1:6)./[widths;half].';
    model.a = zeros(8);
    model.a(1:2,3:4) = eye(2);
    model.a(3:8,5:8) = map(:,1:4);
    model.b = [zeros(2);map(:,5:6)];
    model.bias = [zeros(2,1);field.center-map*[center;u]];
    model.noise = [zeros(2,1);sum(abs(field.generator(:,7:end)),2)+field.remainder];
    model.speed = abs(field.center)+radius(field);
    model.imuMap = acc.generator(:,1:6)./[widths;half].';
    model.imuBias = acc.center-model.imuMap*[center;u];
    model.imuError = sum(abs(acc.generator(:,7:end)),2)+acc.remainder;
    model.region = [center-widths,center+widths];
    next = nonlinearBicycleModel.sample(reference,guide,cfg);
end

function [monitor,room,step] = localTubeMonitor(model,o,sensor,range,cfg,s,widths,needsFix,start)
    % Enclose the true relative position and speed at each left mesh point.
    % Lipschitz reserves to the next point rule out a first domain exit.
    count = max(8,cfg.outputFeedback.validationSubsteps);
    dt = cfg.controller.sampleTime/count;
    time = start+dt*(0:count-1);
    [center,radius] = predictiveSafetyGeometry.arcDisk(o,time);
    signs = [1 1;1 -1;-1 1;-1 -1];
    rows = blkdiag(-signs,-signs,[eye(4);-eye(4)]);
    limits = [repmat(range,4,1);repmat(sensor.relativeSpeedMax,4,1); ...
        model.region(:,2);-model.region(:,1)];
    speeds = [repmat(sensor.relativeSpeedMax,2,1);sensor.flow.lc+model.speed(1:2);model.speed(3:6)];
    direct = zeros(size(rows,1),2);
    if needsFix
        imu = signs*model.imuMap;
        rows = [rows;zeros(4,4),imu(:,1:4)];
        direct = [direct;imu(:,5:6)];
        limits = [limits;(sensor.imuAccelerationMax-sensor.accelerationError ...
            -signs*model.imuBias-abs(signs)*model.imuError)];
    end
    limits = limits-abs(rows)*speeds*dt-1e-9;
    bounds = repmat(limits,1,count);
    bounds(1:4,:) = bounds(1:4,:)-signs*[real(center);imag(center)]-sqrt(2)*radius;
    bounds(5:8,:) = bounds(5:8,:)-signs*[real(o.x(2));imag(o.x(2))] ...
        -sqrt(2)*(o.rx(2)+sensor.flow.lc*time);
    monitor = zeros(numel(bounds),10);
    room = zeros(size(monitor,1),1);
    a = model.a;
    comparison = abs(a)-diag(abs(diag(a)))+diag(diag(a));
    flow = expm(dt*[a model.b model.bias;zeros(3,11)]);
    growth = expm(dt*[comparison model.noise;zeros(1,9)]);
    nominal = eye(11);
    envelope = eye(9);
    for j = 1:count
        hard = rows*nominal(1:8,:);
        hard(:,9:10) = hard(:,9:10)+direct;
        idx = (j-1)*numel(limits)+(1:numel(limits));
        monitor(idx,:) = hard(:,1:10);
        margin = predictiveSafetyGeometry.tubeSupport(hard(:,1:8)*s,widths);
        room(idx) = bounds(:,j)-hard(:,11)-margin-abs(rows)*max(0,envelope(1:8,end));
        nominal = flow*nominal;
        envelope = growth*envelope;
    end
    step = struct('phi',nominal(1:8,1:8),'gamma',nominal(1:8,9:10), ...
        'bias',nominal(1:8,11),'error',max(0,envelope(1:8,end)));
end
