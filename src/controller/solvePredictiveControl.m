function [result,diagnostics,problem] = solvePredictiveControl(interface,request)
%solvePredictiveControl Raw-sensor PCBF with CasADi/IPOPT.
% A tightened slack LP and a minimum-intervention QP share a verified
% output-feedback tube. On timeout evaluate the retained feedback policy.
    assert(nargin==2 && (ischar(interface) || isstring(interface)) && isequal(string(interface),"outputFeedback"), ...
        'collisionAvoidanceController:invalidSolverInterface','Expected the outputFeedback interface.');
    if ~isfield(request,'callTimer'),request.callTimer=tic;end
    cfg=collisionAvoidanceControllerConfig(request.cfg);
    diagnostics=[];problem=[];
    assert(ismember(string(request.operation),["step","prepareStep"]), ...
        'collisionAvoidanceController:invalidAction','Expected a raw sensor step.');
    assert(isempty(request.previousState) || (isfield(request.previousState,'kind') && ...
        isequal(request.previousState.kind,"tubePcbf-v6")), ...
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
        assert(previous.kind=="tubePcbf-v6" && isequaln(compatible,cfg) && ...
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
                'peak',0,'slack',0,'nodeSeparationCertified',true,'nodeClearanceCertified',true, ...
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
        plan.angle = plan.angle+sum(frame.durations.*frame.yawRate);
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
                    localRespectsFloor(fresh,best,cfg) && localPrefer(fresh,best,data.proposal,cfg)))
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
    [score,info.slack] = predictiveSafetyGeometry.planScore(best);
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
    state = struct('kind',"tubePcbf-v6",'configuration',cfg,'contract',contract, ...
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
    % Use the tighter of two valid velocity readouts. The second uses the
    % saved target arc, measured yaw rotation and current relative velocity.
    velocity = o.v;
    if o.rv>step.readout(4)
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

function [best,status] = localTubeSearch(data,stored,cfg,timer,budget)
    % The stored policy is a separate feasible branch in its original frame.
    % Never surrender an existing strict-separation certificate on replacement.
    m = data.contract.steps;
    peakLimit = Inf;
    if ~isempty(stored)
        [~,peak] = predictiveSafetyGeometry.planCost(stored);
        if peak<cfg.outputFeedback.clearanceMeters,peakLimit = peak;end
    end
    p = localTubeRows(data,localTubeOptions(data.contract),cfg,peakLimit);
    best = [];
    status = "terminal or operating bounds unavailable";
    if isempty(p),return;end
    seed = data.guide(:);
    best = localTubeCandidate(p,seed);
    if m==0
        status = "direct handoff";
        return
    end

    % Stage one: one slack per tightened node and one shared terminal
    % reserve slack. Physical terminal entry stays in the hard rows.
    proposal = data.proposal;
    best = choose(best,data.nominal(:),[]);
    n = 2*m;
    offset = [p.deficit(:,1)+(0:m-1)'*p.increment;p.reserve(:,1)+m*p.increment];
    a = [p.deficit(:,2:end);p.reserve(:,2:end)];
    incidence = blkdiag(eye(m),ones(4,1));
    rows = [p.hard zeros(size(p.hard,1),m+1);a -incidence;zeros(m+1,n) -eye(m+1)];
    bound = [p.limit;-offset;zeros(m+1,1)];
    if ~isempty(best),seed = best.originalInputs(:);end
    short = offset+a*seed;
    initial = [seed;max(0,[short(1:m);max(short(m+1:end))])];
    [value,status] = localTubeOptimize(rows,bound,initial,[],timer,budget,cfg);
    if ~isempty(value)
        best = choose(best,value(1:n),[]);
    end
    if isempty(best),return;end
    [cost,caps] = predictiveSafetyGeometry.planScore(best);
    if ~isempty(stored) && cost>predictiveSafetyGeometry.planScore(stored)
        best = [];
        status = status+" / retained lower slack cost";
        return
    end

    % Stage two: protect each attained slack, not just their sum.
    % Project the proposed first input in actuator-normalized coordinates.
    rows = [p.hard;a];
    bound = [p.limit;incidence*caps-offset];
    baseline = best.originalInputs(:);
    [value,second] = localTubeOptimize(rows,bound,baseline,proposal,timer,budget,cfg);
    if ~isempty(value)
        best = choose(best,value,caps);
    end
    status = status+" / "+second;
    best.programSizes = [3*m+1 2*m];
    best.stageOneSlack = caps;
    best.proposal = proposal;
    best.stageOneInput = baseline(1:2);

    function selected = choose(selected,v,slack)
        trial = localTubeCandidate(p,v);
        if isempty(trial),return;end
        if isempty(slack)
            if isempty(selected) || localPrefer(trial,selected,proposal,cfg)
                selected = trial;
            end
        else
            [~,actual] = predictiveSafetyGeometry.planScore(trial);
            if all(actual<=slack) && localDeviation(trial,proposal,cfg)<=localDeviation(selected,proposal,cfg)
                selected = trial;
            end
        end
    end
end

function ok = localRespectsFloor(fresh,stored,cfg)
    [~,peak] = predictiveSafetyGeometry.planCost(stored);
    [~,candidatePeak] = predictiveSafetyGeometry.planCost(fresh);
    ok = peak>=cfg.outputFeedback.clearanceMeters || candidatePeak<=peak;
end

function better = localPrefer(fresh,other,proposal,cfg)
    a = predictiveSafetyGeometry.planScore(fresh);
    b = predictiveSafetyGeometry.planScore(other);
    better = a<b || (a==b && localDeviation(fresh,proposal,cfg)<localDeviation(other,proposal,cfg));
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
        m = (numel(initial)-1)/3;
        objective = sum(v(2*m+1:end));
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
    signed = zeros(numel(p.steps),1);
    for i = 1:numel(p.steps)
        step = p.steps(i);
        if any(~(step.monitor*[nominal(:,i);controls(:,i)]<=step.room)),return;end
        signed(i) = p.design-step.targetBound+step.padding+step.yawSlope*nominal(3,i) ...
            +step.normal.'*nominal(1:2,i);
        nominal(:,i+1) = step.phi*nominal(:,i)+step.gamma*controls(:,i)+step.bias;
    end
    if any(~isfinite(nominal),'all') || any(~isfinite(signed)),return;end
    term = p.terminal;
    final = nominal(:,end);
    entry = term.target-final(1:2);
    term.gap = term.referenceGap-max(term.faces*(entry-term.reference)+term.padding);
    term.valid = term.gap>=p.design && all(final(3:6)-term.radius>=term.domain(:,1) & ...
        final(3:6)+term.radius<=term.domain(:,2));
    if ~term.valid,return;end
    plan = struct('times',p.times,'first',1,'originalInputs',controls, ...
        'inputs',controls(:,1:min(1,end)),'readout',p.initial,'angle',0,'gaps',p.design-signed, ...
        'nominal',nominal,'shortfall',max(0,signed),'terminal',term,'tube',p, ...
        'scope',"Control nodes only. Conditional on model and sensor bounds. Rounding unverified.");
end

function p = localTubeRows(data,options,cfg,peakLimit)
    % Six real coordinates: ego displacement from the plan origin (m),
    % lifted yaw (rad), body velocity (m/s), yaw rate (rad/s).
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
    deficit = zeros(m,n+1);
    z = [data.initial zeros(6,n)];
    previous = [data.previous zeros(2,n)];
    previousMargin = zeros(2,1);
    % The first nine columns are shared by the target arc and the ego.
    % Later columns realize the directional incremental support recursion.
    widths = [2 6 1];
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
        step.kernel = t.kernel(:,i).';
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
        targetSupport = predictiveSafetyGeometry.rotationSupport(data.shapes(:,2), ...
            t.yaw(i),t.yawRadius(i),-axis.');
        step.targetBound = axis.'*target(1:2)-targetSupport;
        [~,slope,intercept] = predictiveSafetyGeometry.nodePadding( ...
            axis.'*relative(1:2,:),relative(3,:),leftYaw, ...
            data.shapes(:,1),axis.',reference(3,i),widths,state);
        row = [axis.' slope zeros(1,3)];
        step.directionScale = norm(row/chol(step.metric));
        step.directionalRadius = predictiveSafetyGeometry.tubeSupport( ...
            row*relative(:,10:end),widths(4:end))/step.directionScale;
        step.sharedMargin = predictiveSafetyGeometry.adverseSupport( ...
            row*relative(:,1:9),widths(1:3),state);
        step.clearanceMargin = step.sharedMargin+step.arcMargin+ ...
            step.directionScale*step.directionalRadius;
        step.normal = axis;
        step.yaw = leftYaw;
        step.yawSlope = slope;
        step.padding = intercept+step.clearanceMargin;
        deficit(i,:) = row*z;
        deficit(i,1) = deficit(i,1)+d-step.targetBound+step.padding;

        % No first correction. Subsequent measurements only affect the
        % physical state through Gamma*K. Keep the arc remainder once here.
        if i==1
            step.readout = [0;0;0;o.rv;o.rv;sensor.yawRateError];
            step.noise = zeros(6,1);
            estimate = zeros(size(response));
        else
            [step.readout,step.noise] = localReadoutBounds(t,i,time,o,sensor,estimation,distance);
            estimate = [relative,diag(step.noise)];
            widths = [widths 2 1 2 1];
            response(:,end+1:sum(widths)) = 0;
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
        widths = [widths ones(1,6)];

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
    % correction in the transition to neutral. Soften only the extra reserve.
    target = [real(centers(end));imag(centers(end))];
    ref = target-z(1:2,:)*[1;data.guide(:)];
    gap = terminalSafeSet.sweptGap(t,data.shapes,c,complex(ref(1),ref(2)));
    if ~isfinite(gap) || gap<d,return;end
    relative = -response(1:2,:);
    relative(:,1:9) = relative(:,1:9)+localTargetError(t,m+1,data.time(end),o);
    faces = [1 1;1 -1;-1 1;-1 -1];
    padding = predictiveSafetyGeometry.tubeSupport(faces*relative,widths)+sqrt(2)*t.kernelLoss(end);
    radius = predictiveSafetyGeometry.tubeSupport(response(3:6,:),widths);
    entry = -faces*z(1:2,:);
    entry(:,1) = entry(:,1)+faces*target;
    reserve = entry;
    reserve(:,1) = reserve(:,1)-faces*ref+padding+d-gap;
    rows = [z(3:6,:);-z(3:6,:);entry;previous;-previous];
    limits = [domain(:,2)-radius;-domain(:,1)-radius;c.directionalHandoff(3)-padding; ...
        rate-previousMargin;rate-previousMargin];
    hard{end} = [rows(:,1)-limits,rows(:,2:end)];
    hard = [vertcat(hard{:});reserve];
    if isfinite(peakLimit)
        hard = [hard;deficit(:,1)-peakLimit deficit(:,2:end)];
    end
    hard = hard(hard(:,1)~=-Inf,:);
    assert(all(isfinite([hard;deficit]),'all'),'tubePcbf:bounds','Nonfinite prediction row.');
    terminal = struct('faces',faces,'domain',domain,'radius',radius,'padding',padding, ...
        'reference',ref,'target',target,'referenceGap',gap,'input',zeros(2,1), ...
        'metric',q,'directionalHandoff',c.directionalHandoff);
    p = struct('initial',data.initial,'steps',[steps{:}],'times',state.time+data.time, ...
        'design',d,'increment',d/max(1,m),'hard',hard(:,2:end),'limit',-hard(:,1), ...
        'deficit',deficit,'reserve',reserve,'widths',widths,'terminal',terminal);
end

function map = localTargetError(t,i,time,o)
    % Initial velocity and radar errors in the same frozen coordinates.
    l = t.kernel(:,i).'*chol(o.p,'lower');
    radar = kron(real(l),eye(2))+kron(imag(l),[0 -1;1 0]);
    map = [time*o.rv*eye(2),radar,zeros(2,1)];
end

function [width,noise] = localReadoutBounds(t,i,time,o,sensor,estimation,distance)
    angle = time*sensor.yawRateError;
    chord = min(2,angle);
    radar = sqrt(estimation*diag(sensor.flow.radar.p));
    position = radar(1)+chord*distance+t.kernelLoss(i);
    velocity = t.velocityRadius(i)+radar(2)+chord*t.speed(2,i);
    noise = [position;position;angle;velocity;velocity;sensor.yawRateError];
    width = noise;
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
    next = nonlinearBicycleModel.sample(reference,guide,cfg);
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
