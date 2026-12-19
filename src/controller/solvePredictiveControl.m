function [result,diagnostics,problem] = solvePredictiveControl(interface,request)
%solvePredictiveControl Raw-sensor PCBF with CasADi/IPOPT.
% Rank eligible replays by strict separation, common area and cruise cost.
    assert(nargin==2 && (ischar(interface) || isstring(interface)) && isequal(string(interface),"outputFeedback"), ...
        'collisionAvoidanceController:invalidSolverInterface','Expected the outputFeedback interface.');
    if ~isfield(request,'callTimer'),request.callTimer=tic;end
    cfg=collisionAvoidanceControllerConfig(request.cfg);
    diagnostics=[];problem=[];
    assert(ismember(string(request.operation),["step","prepareStep"]), ...
        'collisionAvoidanceController:invalidAction','Expected a raw sensor step.');
    assert(isempty(request.previousState) || (isfield(request.previousState,'kind') && ...
        isequal(request.previousState.kind,"tubePcbf-v2")), ...
        'ellipsoidPcbf:continuation','Expected a retained directional tube.');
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
        assert(all(isfield(prior,{'s','a','b','q','rs','ra','rb','rq'})) && ...
            ~isfield(block,'initialHypotheses') && ~isfield(block,'initialEgoState'), ...
            'ellipsoidPcbf:prior','Supply a single complete ellipsoid prior.');
        options = contract.observer;
        assert(options.sampleTime==h,'ellipsoidPcbf:period','Observer and control holds must match.');
        assert(options.rearDistance==cfg.target.rearAxleDistance, ...
            'ellipsoidPcbf:contract','Target geometry differs from the design.');
        observer = onlineNrmmTrackingRuntime("ellipsoidInitialize",y.time, ...
            [complex(y.relativePosition(1),y.relativePosition(2));prior.s;prior.a], ...
            [options.radarError;prior.rs;prior.ra], ...
            [complex(y.position(1),y.position(2));prior.b;prior.q], ...
            [options.positionError;prior.rb;prior.rq],options);
        budget = cfg.outputFeedback.initializationSolveSeconds;
    else
        lastTime = previous.observer.time;
        if isfield(previous,'neutralTime'),lastTime = previous.neutralTime;end
        compatible = previous.configuration;
        compatible.outputFeedback.maximumSolveSeconds = cfg.outputFeedback.maximumSolveSeconds;
        assert(previous.kind=="tubePcbf-v2" && isequaln(compatible,cfg) && ...
            isequaln(request.reference,previous.reference) && ~isfield(block,'ellipsoidPrior') && ...
            isequal(previous.appliedInput,block.heldInput) && abs(block.time-lastTime-h)<1e-10, ...
            'ellipsoidPcbf:continuation','The stored certificate does not match this interval.');
        contract = previous.contract;
        observer = previous.observer;
        plan = previous.storedPlan;
        checked = predictiveSafetyGeometry.tubeReadout(plan,observer.x);
        expected = plan.terminal.input;
        if ~isempty(checked.inputs),expected = checked.inputs(:,1);end
        assert(isequal(checked.inputs,plan.inputs) && plan.terminal.valid && ...
            size(plan.density,1)==size(plan.originalInputs,2)-plan.first+1, ...
            'ellipsoidPcbf:continuation','Invalid stored tube or handoff.');
        consistent = plan.first>=1 && abs(plan.times(plan.first)-observer.time)<1e-9;
        if isfield(previous,'neutralTime'),consistent = isempty(plan.inputs);end
        assert(isequal(expected,block.heldInput) && consistent, ...
            'ellipsoidPcbf:continuation','Stored inputs and executed prefix disagree.');
        if neutral
            witness = plan.terminal;
            plan.first = numel(plan.times);
            plan.inputs = zeros(2,0);
            plan.density = plan.density([],:);
            previous.storedPlan = plan;
            previous.pcbfValue = 0;
            assert(witness.valid,'ellipsoidPcbf:neutral','Missing neutral membership witness.');
            previous.neutralTime = block.time;
            previous.appliedInput = witness.input;
            info = struct('source',"terminalNeutral",'status',"retained",'area',0, ...
                'peak',0,'pcbfValue',0,'certificate',plan);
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
        plan.density = plan.density(2:end,:);
        plan.gyroAngle = plan.gyroAngle+sum(frame.durations.*frame.yawRate);
        stored = predictiveSafetyGeometry.tubeReadout(plan,observer.x);
        % A correction outside the retained bound signals incompatible
        % sensor or model assumptions. Never silently saturate it.
        j = stored.first;
        margin = stored.tube.steps(j).inputMargin;
        command = stored.inputs(:,1);
        rate = h*[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
        assert(all(abs(command-stored.originalInputs(:,j))<=margin) && ...
            all(abs(command-block.heldInput)<=rate),'tubePcbf:readout', ...
            'The measured correction or its transition exceeds the retained bound.');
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
    [meanSum,peak] = predictiveSafetyGeometry.planCost(best);
    area = h*meanSum;
    margin = cfg.outputFeedback.clearanceMeters;
    score = area+h*cfg.controller.maximumHorizonSteps*margin*(peak>=margin);
    commands = best.inputs;
    if isempty(commands)
        commands = best.terminal.input;
        info.source = "terminal";
    end
    info.area = area;
    info.peak = peak;
    info.pcbfValue = score;
    info.certificate = best;
    state = struct('kind',"tubePcbf-v2",'configuration',cfg,'contract',contract, ...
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
    m = c.steps;
    gain = [0 .005;.02 0]*[eye(2),c.observer.lambda*eye(2),zeros(2)];
    options = struct('stateWidth',[.04;.45;.12;.08],'inputWidth',[.01;.05], ...
        'fraction',.75,'gains',repmat(gain,1,1,m));
    if m>0,options.gains(:,:,1) = 0;end
    if isfield(c,'tube')
        assert(isstruct(c.tube) && isscalar(c.tube),'tubePcbf:contract','Expected one tube design.');
        for name = string(fieldnames(c.tube)).'
            assert(isfield(options,name),'tubePcbf:contract','Unknown tube field %s.',name);
            options.(name) = c.tube.(name);
        end
    end
    validateattributes(options.fraction,{'double'},{'real','finite','scalar','positive','<=',1});
    validateattributes(options.stateWidth,{'double'},{'real','finite','size',[4 1],'positive'});
    validateattributes(options.inputWidth,{'double'},{'real','finite','size',[2 1],'positive'});
    validateattributes(options.gains,{'double'},{'real','finite','size',[2 6 m]});
    assert(m==0 || ~any(options.gains(:,:,1),'all'),'tubePcbf:gain','Fresh plans require a zero first gain.');
end

function [best,status] = localTubeSearch(data,cfg,timer,budget)
    % One propagation for the guide, peak LP, area LP and cruise QP.
    m = data.contract.steps;
    options = localTubeOptions(data.contract);
    p = localTubeRows(data,options,cfg);
    best = [];
    status = "terminal or operating bounds unavailable";
    if isempty(p),return;end
    seed = data.guide(:);
    cap = Inf;
    best = localTubeCandidate(p,seed,cap);
    if m==0
        status = "direct handoff";
        return
    end
    status = "deadline";
    if ~isempty(best),status = "verified guide only";end
    if toc(timer)>=budget,return;end
    % All inequality matrices include their right-hand side separately.
    n = 2*m;
    a = p.deficit(:,2:end);
    offset = p.deficit(:,1);
    peakRows = [p.hard zeros(size(p.hard,1),1);a -ones(4*m,1);zeros(1,n) -1];
    peakBound = [p.limit;-offset;0];
    guide = best;
    peak = [];
    initial = [seed;max([0;offset+a*seed])];
    [value,status] = localTubeOptimize(peakRows,peakBound,[zeros(n,1);1],initial, ...
        [],[],timer,budget,cfg);
    if ~isempty(value)
        peak = localTubeCandidate(p,value(1:n),Inf);
        if ~isempty(peak)
            if isempty(best)
                best = peak;
            else
                q = max(peak.density,[],'all');
                old = max(best.density,[],'all');
                if q<old || (q==old && predictiveSafetyGeometry.ellipsoidBetter(peak,best,data.nominal,cfg))
                    best = peak;
                end
            end
        end
    end
    if isempty(best),return;end
    q = max(best.density,[],'all');
    d = cfg.outputFeedback.clearanceMeters;
    if q<d
        cap = max(q,d-options.fraction*(d-q));
        if cap>=d,cap = q;end
    end
    % Keep the linear witness for the LP. Compare eligible candidates
    % by the actual stored quadratic score, including an uncapped guide.
    if ~isempty(guide) && all(guide.density<=cap,'all') && ...
            predictiveSafetyGeometry.ellipsoidBetter(guide,best,data.nominal,cfg)
        best = guide;
    end
    if ~isempty(peak) && all(peak.density<=cap,'all') && ...
            predictiveSafetyGeometry.ellipsoidBetter(peak,best,data.nominal,cfg)
        best = peak;
    end
    best.peakCap = cap;
    best.peakWitness = q;
    % A scalar per hold bounds all weighted subsets of the four deficits.
    faces = predictiveSafetyGeometry.tubeAreaRows(p.deficit);
    rows = [p.hard zeros(size(p.hard,1),m);faces(:,2:end) -repelem(eye(m),16,1)];
    bound = [p.limit;-faces(:,1)];
    if isfinite(cap)
        rows = [rows;a zeros(4*m,m)];
        bound = [bound;cap-offset];
    end
    cost = [zeros(n,1);ones(m,1)*cfg.controller.sampleTime];
    dimensions = [size(peakRows,2) size(rows,2) size(rows,2)];
    best.programSizes = dimensions;
    linear = best;
    for stage = 1:2
        if toc(timer)>=budget,return;end
        initial = [linear.originalInputs(:);predictiveSafetyGeometry.shortfallMean(linear.density)];
        reference = [];
        weights = [];
        if stage==2
            % The attained epigraph sum is an upper bound. A better iterate
            % can decrease it when the preceding LP stopped prematurely.
            rows = [rows;cost.'];
            bound = [bound;cost.'*initial];
            known = size(best.inputs,2);
            reference = reshape(data.nominal(:,1:known),[],1);
            weights = repmat([1/cfg.outputFeedback.steeringMaximum;1],known,1);
        end
        [value,last] = localTubeOptimize(rows,bound,cost,initial,reference,weights,timer,budget,cfg);
        status = status+" / "+last;
        if isempty(value),continue;end
        trial = localTubeCandidate(p,value(1:n),cap);
        if isempty(trial),continue;end
        if sum(predictiveSafetyGeometry.shortfallMean(trial.density))<sum(initial(n+1:end))
            linear = trial;
        end
        if predictiveSafetyGeometry.ellipsoidBetter(trial,best,data.nominal,cfg)
            best = trial;
            best.programSizes = dimensions;
            best.peakCap = cap;
            best.peakWitness = q;
        end
    end
end

function [value,status] = localTubeOptimize(rows,bound,cost,initial,reference,weights,timer,budget,cfg)
    % CasADi/IPOPT solves the affine LP or convex QP. All candidate
    % commands are checked independently of the termination code.
    value = [];
    status = "deadline";
    if toc(timer)>=budget,return;end
    v = casadi.SX.sym('tube',numel(initial),1);
    objective = cost.'*v;
    if ~isempty(reference)
        deviation = weights.*(v(1:numel(reference))-reference);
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


function plan = localTubeCandidate(p,v,cap)
    plan = [];
    if any(~isfinite(v)) || any(~(p.hard*v<=p.limit)),return;end
    controls = reshape(v,2,[]);
    nominal = p.initial;
    for i = 1:size(controls,2)
        step = p.steps(i);
        nominal(:,i+1) = step.phi*nominal(:,i)+step.gamma*controls(:,i)+step.bias;
    end
    % Replay hard and clearance rows in the original state coordinates.
    % Optimization epigraph variables are never used for the stored score.
    signed = zeros(size(controls,2),4);
    bend = zeros(size(controls,2),1);
    for i = 1:numel(p.steps)
        step = p.steps(i);
        if any(~(step.monitor*[nominal(:,i);controls(:,i)]<=step.room)),return;end
        gaps = p.blend*(nominal(1:2,i:i+1).'*step.normal)-step.padding;
        signed(i,:) = (p.design-gaps).';
        bend(i) = step.bend;
    end
    if any(~isfinite(nominal),'all') || any(~isfinite(signed) | signed>cap,'all'),return;end
    density = max(0,signed);
    for i = 1:numel(p.steps)
        step = p.steps(i);
        yaw = nominal(7,i:i+1).';
        bounds = step.joint.bounds+p.blend*(step.joint.slopes.*yaw);
        signed(i,:) = signed(i,:)+min(0,min(bounds,[],2)-step.padding).';
    end
    sharp = predictiveSafetyGeometry.quadraticShortfall(signed,bend);
    if any(~isfinite([sharp.average;sharp.maximum])),return;end
    term = p.terminal;
    final = nominal(:,end);
    term.gap = min(term.axes.'*final(1:2)-term.padding);
    term.valid = term.gap>=p.design && all(final(7:10)-term.radius>=term.domain(:,1) & ...
        final(7:10)+term.radius<=term.domain(:,2));
    % The range rows were checked with all hard inequalities above.
    term.gap = min(term.gap,p.design);
    if ~term.valid,return;end
    plan = struct('times',p.times,'first',1,'gyroAngle',0,'originalInputs',controls, ...
        'nominal',nominal,'gains',p.gains,'density',density,'terminal',term, ...
        'tube',p,'sharp',sharp,'scope',"conditional real-arithmetic tube, floating point unverified");
    plan = predictiveSafetyGeometry.tubeReadout(plan,p.radar);
end

function p = localTubeRows(data,options,cfg)
    % Real state order: p(2), s(2), aC(2), relative yaw, vx, vy, yaw rate.
    % Column one of every nominal map is its constant term.
    state = data.observer;
    o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
    c = data.contract;
    m = c.steps;
    n = 2*m;
    h = cfg.controller.sampleTime;
    d = cfg.outputFeedback.clearanceMeters;
    sensor = state.cfg;
    range = min(sensor.rangeMax,cfg.collision.encounterRangeMeters);
    radar = reshape([real(state.x).';imag(state.x).'],[],1);
    initial = [radar;data.initial(3:6)];
    z = [initial zeros(10,n)];
    response = blkdiag(kron(chol(state.p,'lower'),eye(2)),zeros(1,0),o.rv*eye(2),sensor.yawRateError);
    widths = [6 2 1];
    rate = h*[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
    [lo,hi] = nonlinearBicycleModel.inputBounds(cfg);
    hi(1) = cfg.outputFeedback.steeringMaximum;
    lo(1) = -hi(1);
    [axes,loss] = terminalSafeSet.directionalHandoff(data.target,data.shapes,c,d);
    if isempty(axes),p = [];return;end
    normal = c.normal/norm(c.normal);
    domain = c.terminalDomain;
    if any(~isfinite(loss)) || ~o.resolved || any(~isfinite(o.parameterBox),'all') || ...
            any(data.target.speed(1,:)<=0) || any(lo>0 | hi<0) || ...
            any(data.target.speed(2,:)>sensor.targetSpeedMax)
        p = [];
        return
    end
    hard = cell(m+1,1);
    blend = predictiveSafetyGeometry.tubeNodes();
    deficit = zeros(4*m,n+1);
    steps = cell(1,m);
    previous = [data.previous zeros(2,n)];
    oldResponse = zeros(2,sum(widths));
    reference = data.initial;
    leftYaw = [0 0];
    link = [];
    % One initial ratio box over the whole maneuver, split twice per axis.
    partitions = 2;
    half = diff(o.parameterBox,1,2)/(2*partitions);
    centers = o.parameterBox(:,1)+half*(1:2:2*partitions);
    cells = centers(1,:)+1i*centers(2,:).';
    arc = struct('z',cells(:).','half',half,'initial',response, ...
        'w',o.w,'a',state.x(3),'vmax',sensor.targetSpeedMax);
    [arc.map,arc.error] = predictiveSafetyGeometry.arcMap(0,arc.z,arc.half);
    joint = state;
    lastError = -response(1:6,:);
    for i = 1:m
        % Append one six-dimensional radar ball and three phase-error disks.
        readout = response(1:6,:);
        if i>1
            time = (i-1)*h;
            design = sensor.flow.radar;
            tau = 1+exp(-design.alpha*time)*(state.tau-1);
            scale = sqrt(tau);
            phase = min(2,time*sensor.yawRateError);
            radius = phase*[sensor.rangeMax;sensor.relativeSpeedMax;sensor.flow.lc];
            e = [scale*kron(chol(design.p,'lower'),eye(2)),kron(diag(radius),eye(2))];
            columns = size(readout,2)+(1:6);
            currentError = [zeros(size(readout)),e];
            history = link;
            link = localReadoutLink(state,lastError,currentError,columns,time,h, ...
                o.upcoming,i==2,steps{i-1});
            link.previous = localLinkHistory(history,2);
            lastError = currentError;
            readout = [readout,e];
            widths = [widths 6 2 2 2];
            response(:,sum(widths)) = 0;
        end
        input = zeros(2,n+1);
        input(:,2*i:2*i+1) = eye(2);
        uResponse = options.gains(:,:,i)*readout;
        oldResponse(:,end+1:sum(widths)) = 0;
        slew = predictiveSafetyGeometry.tubeSupport(uResponse-oldResponse,widths,link);
        margin = predictiveSafetyGeometry.tubeSupport(uResponse,widths,link);
        [model,next] = localTubeField(reference,data.guide(:,i),options,c,cfg);
        [drift,mismatch] = localTubeDrift(o,sensor,i,h);
        model.a(5:6,5:6) = [real(drift) -imag(drift);imag(drift) real(drift)];
        model.noise(5:6) = mismatch;
        [monitor,room,step] = localTubeMonitor(model,sensor,range,cfg, ...
            response,uResponse,widths,i<m,link);
        rows = [input;-input;input-previous;previous-input;monitor*[z;input]];
        limits = [min(hi,model.hi)-margin;-max(lo,model.lo)-margin;rate-slew;rate-slew;room];
        hard{i} = [rows(:,1)-limits,rows(:,2:end)];
        oldResponse = uResponse;
        previous = input;
        % An unrestricted signed-distance dual witness from the reference.
        center = data.target.center(i)+data.time(i)*o.v;
        target = [real(center);imag(center);data.target.yaw(i);zeros(4,1);data.shapes(:,2)];
        [~,gradient] = predictiveSafetyGeometry.rectangleClearanceNumeric( ...
            reference(1:3),target,data.shapes(:,1));
        axis = -gradient(1:2);
        if norm(axis)==0,axis = normal;end
        axis = axis/norm(axis);
        acceleration = localCornerBound(data,i,model,axis);
        zNext = step.phi*z+step.gamma*input;
        zNext(:,1) = zNext(:,1)+step.bias;
        nextResponse = [step.phi*response+step.gamma*uResponse,diag(step.error)];
        nextWidths = [widths ones(1,10)];
        % Interpolate first, then take the adverse support. Later residuals
        % have zero coefficients at the left knot. Keep corner labels fixed.
        adverse = [-axis.'*response(1:2,:),zeros(1,numel(step.error)); ...
            -axis.'*nextResponse(1:2,:)];
        % All contributing yaw intervals follow from hard rows. At a shared
        % knot use both regions and the yaw reachable within this hold.
        nextYaw = domain(1,:);
        if i<m,nextYaw = next(3)+[-1 1]*options.stateWidth(1);end
        yawRanges = [model.region(1,:);nextYaw;leftYaw+h*model.region(4,:)];
        rightYaw = [max(yawRanges(:,1)),min(yawRanges(:,2))];
        if rightYaw(1)>rightYaw(2)
            p = [];
            return
        end
        step.yaw = [leftYaw;rightYaw];
        leftYaw = rightYaw;
        egoCorners = zeros(2,4);
        targetCorners = zeros(2,4);
        for endpoint = 1:2
            k = i+endpoint-1;
            yaw = step.yaw(endpoint,:);
            [~,~,egoCorners(endpoint,:)] = predictiveSafetyGeometry.rotationSupport( ...
                data.shapes(:,1),mean(yaw),diff(yaw)/2,axis.');
            [~,~,targetCorners(endpoint,:)] = predictiveSafetyGeometry.rotationSupport( ...
                data.shapes(:,2),data.target.yaw(k),data.target.yawRadius(k),-axis.');
        end
        padding = predictiveSafetyGeometry.tubeClearance(adverse,nextWidths, ...
            egoCorners,targetCorners,acceleration*h^2/2,link,joint);
        plant = step.plant;
        plant.phi = step.phi(1:6,1:6);
        arc.plants{i} = plant;
        [arc.map(3*i+(1:3),:),arc.error(3*i+(1:3),:)] = ...
            predictiveSafetyGeometry.arcMap(i*h,arc.z,arc.half);
        turn = [response(7,:) zeros(1,10);nextResponse(7,:)];
        step.joint = predictiveSafetyGeometry.jointPadding(adverse,turn,step.yaw, ...
            data.shapes(:,1),axis.',targetCorners,acceleration*h^2/2,nextWidths,link,joint,arc);
        nodes = -axis.'*[z(1:2,:) zNext(1:2,:)];
        projected = blend*reshape(nodes,n+1,2).';
        projected(:,1) = projected(:,1)+d+padding;
        deficit(4*i-3:4*i,:) = projected;
        step.normal = axis;
        step.acceleration = acceleration;
        step.bend = acceleration*h^2/2;
        step.padding = padding;
        step.inputResponse = uResponse;
        step.knotResponse = nextResponse;
        step.slew = slew;
        step.inputMargin = margin;
        step.monitor = monitor;
        step.room = room;
        step.drift = drift;
        step.mismatch = mismatch;
        step.link = link;
        steps{i} = step;
        reference = next;
        z = zNext;
        response = nextResponse;
        widths = nextWidths;
    end
    % Joint terminal position projection, state domain and final transition.
    oldResponse(:,end+1:sum(widths)) = 0;
    terminalRate = rate-predictiveSafetyGeometry.tubeSupport(oldResponse,widths,link);
    radius = predictiveSafetyGeometry.tubeSupport(response(7:10,:),widths,link);
    padding = loss+predictiveSafetyGeometry.adverseSupport(-axes.'*response(1:2,:),widths,link,joint);
    limits = [domain(:,2)-radius;-domain(:,1)-radius;-d-padding;terminalRate;terminalRate];
    rows = [z(7:10,:);-z(7:10,:);-axes.'*z(1:2,:);previous;-previous];
    rangeLimit = c.directionalHandoff(3);
    % An inscribed diamond ensures the range premise for every error.
    faces = [1 1;1 -1;-1 1;-1 -1];
    rows = [rows;faces*z(1:2,:)];
    limits = [limits;rangeLimit-predictiveSafetyGeometry.tubeSupport( ...
        faces*response(1:2,:),widths,link)];
    hard{end} = [rows(:,1)-limits,rows(:,2:end)];
    hard = vertcat(hard{:});
    hard = hard(hard(:,1)~=-Inf,:);
    assert(all(isfinite([hard;deficit]),'all'),'tubePcbf:bounds','Nonfinite prediction row.');
    terminal = struct('normal',normal,'axes',axes,'domain',domain,'radius',radius,'padding',padding, ...
        'input',zeros(2,1),'directionalHandoff',c.directionalHandoff);
    p = struct('initial',initial,'steps',[steps{:}],'times',state.time+data.time,'design',d, ...
        'hard',hard(:,2:end),'limit',-hard(:,1),'deficit',deficit,'gains',options.gains, ...
        'widths',widths,'radar',state.x,'terminal',terminal,'blend',blend);
end

function history = localLinkHistory(history,count)
    if count==0
        history = [];
    elseif ~isempty(history)
        history.previous = localLinkHistory(history.previous,count-1);
    end
end

function link = localReadoutLink(state,last,current,columns,time,h,schedule,first,step)
    % Bound the actual readout difference over the PRECEDING hold.
    % The observer signal through this knot is covered by earlier hard rows.
    sensor = state.cfg;
    design = sensor.flow.radar;
    phase = min(2,time*sensor.yawRateError);
    tau = 1+max(exp(-design.alpha*[time-h,time])*(state.tau-1));
    acceleration = sensor.flow.lc+sqrt(tau*design.p(3,3));
    % The mismatch in scheduled drift is separate from the shared target residual.
    rho = design.epsilon+phase*sensor.rangeMax;
    accel = sensor.accelerationError+phase*(sensor.imuAccelerationMax+sensor.accelerationError);
    f = design.f;
    comparison = abs(f)-diag(abs(diag(f)))+diag(diag(f));
    forcing = abs(design.gain)*rho+[0;accel;0];
    last(:,end+1:size(current,2)) = 0;
    drift = sqrt(10)*design.omegaMax;
    delta = drift+abs(step.drift);
    if first && schedule.duration==h,delta = abs(schedule.center-step.drift);end
    f(3,3) = f(3,3)+step.drift;
    phi = expm(h*f);
    transition = kron(real(phi),eye(2))+kron(imag(phi),[0 -1;1 0]);
    comparison(3,3) = comparison(3,3)+real(step.drift);
    forcing(3) = forcing(3)+delta*acceleration;
    envelope = expm(h*[comparison forcing;zeros(1,4)]);
    data = step.plant;
    data.difference = current-transition*last;
    data.radius = max(0,envelope(1:3,4));
    data.shared = predictiveSafetyGeometry.sharedResponse( ...
        design.gain,step.drift,h,step.mismatch);
    link = struct('columns',columns,'factor',current(:,columns), ...
        'joint',data,'driftDifference',delta);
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
    field = [-cf*acc(1)+sf*acc(2);-sf*acc(1)-cf*acc(2);f(3:6)];
    % Component-wise residual covers all parameter and nonlinear symbols.
    map = field.generator(:,1:6)./[widths;half].';
    indices = [3 4 7:10];
    model.a = zeros(10);
    model.a(1:4,3:6) = eye(4);
    model.a(indices,7:10) = map(:,1:4);
    model.b = zeros(10,2);
    model.b(indices,:) = map(:,5:6);
    model.bias = zeros(10,1);
    model.bias(indices) = field.center-map*[center;u];
    model.noise = zeros(10,1);
    model.noise(indices) = sum(abs(field.generator(:,7:end)),2)+field.remainder;
    model.speed = abs(field.center)+radius(field);
    model.acceleration = norm(abs(acc.center)+radius(acc));
    model.negativeEgo = field(1:2);
    model.imuMap = acc.generator(:,1:6)./[widths;half].';
    model.imuBias = acc.center-model.imuMap*[center;u];
    model.imuError = sum(abs(acc.generator(:,7:end)),2)+acc.remainder;
    model.region = [center-widths,center+widths];
    next = nonlinearBicycleModel.sample(reference,guide,cfg);
end

function [drift,bound] = localTubeDrift(o,cfg,index,h)
    % Transport the root ratio box to the entire upcoming hold.
    drift = 0;
    bound = cfg.flow.jerk;
    if index==1
        drift = o.upcoming.center;
        bound = o.upcoming.bound;
        return
    end
    box = o.parameterBox;
    times = [index-1;index]*h;
    scale = 1+times*box(1,:);
    if ~all(isfinite(scale),'all') || min(scale,[],'all')<=0,return;end
    sigma = box(1,:)./scale;
    omega = scale(:)*box(2,:);
    cap = cfg.flow.radar.omegaMax;
    span = [min(sigma,[],'all'),max(sigma,[],'all'); ...
        max(-cap,min(omega,[],'all')),min(cap,max(omega,[],'all'))];
    assert(all(span(:,1)<=span(:,2)),'tubePcbf:motion','Empty drift range.');
    [center,radius] = nrmmTargetParameters.generatorDisk(span);
    if radius*cfg.flow.lc<bound
        drift = center;
        bound = radius*cfg.flow.lc;
    end
end

function [monitor,room,step] = localTubeMonitor(model,sensor,range,cfg,s,u,widths,needsFix,link)
    % Left-grid rate reserves rule out a first exit even between knots.
    % Use inscribed diamonds for range, relative speed and IMU limits.
    count = max(8,cfg.outputFeedback.validationSubsteps);
    dt = cfg.controller.sampleTime/count;
    signs = [1 1;1 -1;-1 1;-1 -1];
    rows = blkdiag(signs,signs,zeros(0,2),[eye(4);-eye(4)]);
    limits = [repmat(range,4,1);repmat(sensor.relativeSpeedMax,4,1); ...
        model.region(:,2);-model.region(:,1)];
    speeds = [sensor.relativeSpeedMax; sensor.relativeSpeedMax; ...
        sensor.flow.lc+model.speed(1:2);0;0;model.speed(3:6)];
    direct = zeros(size(rows,1),2);
    if needsFix
        % Enforce the IMU contract before relying on the next correction.
        % Enclose the true body acceleration plus the sensor disk.
        imu = signs*model.imuMap;
        rows = [rows;zeros(4,6),imu(:,1:4)];
        direct = [direct;imu(:,5:6)];
        imuLimit = sensor.imuAccelerationMax-sensor.accelerationError ...
            -signs*model.imuBias-abs(signs)*model.imuError;
        limits = [limits;imuLimit];
    end
    limits = limits-abs(rows)*speeds*dt-1e-9;
    monitor = zeros(numel(limits)*count,12);
    room = zeros(size(monitor,1),1);
    a = model.a;
    comparison = abs(a)-diag(abs(diag(a)))+diag(diag(a));
    % Exponentiate once per hold. The final column integrates a constant
    % componentwise residual through the Metzler comparison generator.
    flow = expm(dt*[a model.b model.bias;zeros(3,13)]);
    growth = expm(dt*[comparison model.noise;zeros(1,11)]);
    nominal = eye(13);
    envelope = eye(11);
    for j = 0:count
        map = nominal(1:10,:);
        local = max(0,envelope(1:10,end));
        if j==count,break;end
        hard = rows*map;
        hard(:,11:12) = hard(:,11:12)+direct;
        idx = j*numel(limits)+(1:numel(limits));
        monitor(idx,:) = hard(:,1:12);
        margin = predictiveSafetyGeometry.tubeSupport(hard(:,1:12)*[s;u],widths,link);
        room(idx) = limits-hard(:,13)-margin-abs(rows)*local;
        nominal = flow*nominal;
        envelope = growth*envelope;
    end
    step = struct('phi',map(:,1:10),'gamma',map(:,11:12),'bias',map(:,13),'error',local);
    % Retain every other physical remainder in the position and speed rows.
    % Ego states do not depend on the target acceleration.
    noise = model.noise;
    noise(5:6) = 0;
    other = expm(cfg.controller.sampleTime*[comparison noise;zeros(1,11)]);
    step.plant = struct('columns',sum(widths)+(1:6),'error',local(1:6), ...
        'other',max(0,other(1:6,end)));
end

function bound = localCornerBound(data,i,model,axis)
    % Upper bound on the signed second derivative of the pair projection.
    arm = vecnorm(data.shapes(1:2,:))+vecnorm(data.shapes(3:4,:));
    rate = max(abs(model.region(4,:)));
    negativeEgo = axis.'*model.negativeEgo;
    ego = min(model.acceleration,negativeEgo.center+radius(negativeEgo));
    [target,spin] = predictiveSafetyGeometry.targetAccelerationCeiling(data.target,i,axis);
    bound = max(0,ego+target+arm(1)*(model.speed(end)+rate^2)+arm(2)*spin);
end
