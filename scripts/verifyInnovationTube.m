function report = verifyInnovationTube(c,auditFrames)
%verifyInnovationTube Joint observer and vehicle checks, independent of runtime.
% A constant-velocity target and the two held Fiala models use SI units.
% Solve for both gains, optimize a tube, propagate one measured hold and
% solve again without giving the optimizer the old nominal decisions.
% With auditFrames, compare the second decision to exhaustive reoptimization
% in both frames. Keep the physical replay on the inherited plan.
    if nargin<2
        auditFrames = false;
    end
    if nargin==0
        c = innovationTubeConfig();
    end
    o = observerData(c);
    [stages,domain] = heldModels(c,o);
    [stages,minimumEigenvalue,design,problem] = synthesize(c,o,stages);
    track = [c.rangeM;0;c.targetMps-c.initialSpeed;0;0;0];
    % Read out heading at the first observation without feeding it to the solver.
    heading = pcbfTargetHeading(c.initialSpeed,c.velocityRadius, ...
        complex(track(3),track(4)),complex(track(5),track(6)), ...
        c.level*((o.P+o.P')/2),c.plant.target.rearAxleDistance);
    first = solveTube(c,o,stages,1,zeros(6,1),c.level,c.previous,track);
    [negative,firstAudit] = replay(c,o,stages,first,-1,domain,auditFrames);
    [positive,secondAudit] = replay(c,o,stages,first,1,domain,auditFrames);
    checks = [negative;positive];
    report = struct('checks',checks,'observer',o,'stages',stages,'domain',domain, ...
        'minimumEigenvalue',minimumEigenvalue,'first',first,'design',design,'problem',problem, ...
        'frames',[firstAudit;secondAudit],'heading',heading);
end

function o = observerData(c)
    % 4W + N'W + WN = H'H. Q = I covers the three disturbance channels.
    n = diag(ones(2,1),1);
    h = [1,0,0];
    o.W = [64,-16,4;-16,8,-3;4,-3,1.5]/256;
    o.P = o.W\eye(3);
    o.K = o.P*h';
    top = h'*h-n'*o.W-o.W*n-c.alpha*o.W;
    o.minimumEigenvalue = min(eig([top,o.W;o.W,eye(3)]));
    assert(o.minimumEigenvalue>0);
    o.forcing = c.radarErrorM^2+(c.rangeLimitM*c.gyroError)^2 ...
        +(c.accelError+c.relativeSpeedLimitMps*c.gyroError)^2;
    o.decay = exp(-c.alpha*c.h);
    o.source = (1-o.decay)*o.forcing/c.alpha;
    assert(o.decay<=c.contraction && c.contraction<1);
    o.transition = kron(expm(n*c.h),eye(2));
    o.projection = diag([1,1,1,1,0,0]);
    % Weighted Gramian from a block exponential.
    a = n+c.alpha/2*eye(3);
    step = expm([a,o.K*o.K';zeros(3),-a']*c.h);
    gram = step(1:3,4:6)*step(1:3,1:3)';
    o.gram = kron((gram+gram')/2,eye(2));
    o.correction = -o.projection*chol(o.gram,'lower');
end

function [s,domain] = heldModels(c,o)
    h = c.h;
    g = c.gravity;
    t = 2*h;
    % Friction circles and the maximum positive-speed road load cover
    % the whole two-hold region, including the asymmetric default vehicle.
    v = c.plant.vehicle;
    capacity = nonlinearBicycleModel.tireParameters(c.plant).longitudinalForceScale;
    accel = sum(capacity)/v.m;
    front = capacity(1)/v.m;
    yawAccel = [v.lf,v.lr]*capacity/v.Iz;
    yawFront = v.lf*capacity(1)/v.Iz;
    maxSpeed = c.plant.model.speedMaximum;
    road = nonlinearBicycleModel.roadLoad(maxSpeed,c.plant)/v.m;
    dv = c.velocityRadius+g*t;
    assert(accel+road<=g+1e-12 && c.initialSpeed+dv<maxSpeed);
    yaw = c.initialRateBound*t+yawAccel*t^2/2;
    rate = c.initialRateBound+yawAccel*t;
    lower = c.initialSpeed*cos(yaw)-dv;
    lateral = c.initialSpeed*sin(yaw)+dv;
    assert(yaw<c.angleBound && rate<c.rateBound && lower>5.4);
    assert(atan((lateral+max(v.lf,v.lr)*rate)/lower)+max(c.commandMax(1,:))<pi/2);
    % Uniform entry and neutral tire secants (Appendix B).
    dc = sqrt(v.Iz/v.m);
    energy = hypot(c.initialSpeed+dv,dc*rate);
    transverse = hypot(lateral,dc*rate);
    axle = [1,v.lf/dc;1,-v.lr/dc];
    edge = c.cone*vecnorm(axle,2,2);
    secant = -nonlinearBicycleModel.tireForces(atan(edge),0,c.plant)./edge;
    bTire = axle'*diag(secant)*axle/v.m;
    j = [0,1;1,0]/(2*dc);
    limit = c.targetProjectionMps;
    decay = min([eig(bTire);eig(bTire+limit^2*j)])/limit;
    load = c.plant.roadLoad;
    rolling = load.rollingCoefficient+load.rollingSpeedCoefficient*limit ...
        +load.rollingQuarticCoefficient*limit^4;
    loadRate = 0.5*load.airDensity*load.dragCoefficient*load.frontalArea*limit/v.m ...
        +v.gravity*rolling/load.rollingTransitionSpeed;
    assert(decay>0 && decay>=loadRate && energy<limit && transverse<c.cone*lower);
    assert(atan(c.cone)<c.plant.model.sideslipMaximum && limit<maxSpeed ...
        && transverse<c.plant.model.lateralVelocityMaximum ...
        && transverse/dc<c.plant.model.yawRateMaximum);
    % The two holds share the model yaw interval and the same normal.
    % Check the prescribed allowances against the actual geometry.
    assert(yaw+transverse/(dc*decay)<c.terminalYawRad);
    support = @(angleRad) pcbfDiskSupport(1,v,0,angleRad,c.targetLengthM,c.targetWidthM);
    [holdSupportM,targetRadiusM] = support(c.angleBound);
    coastSupportM = support(c.terminalYawRad);
    assert(c.support>=holdSupportM && c.terminalSupportM>=coastSupportM, ...
        'jointTube:footprint','The hold or coast allowance misses the target disk.');
    domain = struct('energyMps',energy,'transverseMps',transverse,'decayPerS',decay, ...
        'yawAccelRadps2',yawAccel,'yawRad',yaw,'targetRadiusM',targetRadiusM, ...
        'holdSupportM',holdSupportM,'coastSupportM',coastSupportM);
    a = eye(6);
    a([1,2,5],[3,4,6]) = h*eye(3);
    b = zeros(6,3);
    b([1,2,5],:) = h^2/2*eye(3);
    b([3,4,6],:) = h*eye(3);
    s = repmat(struct('A',a),1,2);
    zeta = zeros(6);
    level = c.level;
    for i = 1:2
        center = c.ratioCenter(i);
        s(i).G = b*[0,accel;front*center,0;yawFront*center,0];
        angle = c.commandMax(1,i);
        spread = max(abs([c.commandMin(2,i),c.commandMax(2,i)]-center));
        % Rotation loss, front longitudinal force and saturation of both tires.
        dx = accel*c.angleBound+front*angle+road;
        steering = spread*angle+angle^3/6;
        fraction = sqrt(1-c.commandMax(2,i)^2)+c.angleBound;
        dy = accel*fraction+front*steering+road*c.angleBound;
        dr = yawAccel*fraction+yawFront*steering;
        s(i).residual = [dx;dy;dr];
        s(i).box = b*s(i).residual;
        s(i).past = a*o.projection-o.projection*o.transition;
        % The held residual is enclosed by its coordinate box. Keep the
        % IMU disks and past correction separate when evaluating support.
        past = level*s(i).past*zeta*s(i).past';
        box = s(i).box;
        s(i).support = @(rows) abs(rows)*box+readoutSupport(c,rows,i*h) ...
            +readoutSupport(c,-rows*a,(i-1)*h)+sqrt(max(0,sum((rows*past).*rows,2)));
        width = s(i).support(eye(6));
        s(i).E = sqrt(6)*diag(width);
        zeta = o.transition*zeta*o.transition'/o.decay+o.gram;
        level = o.decay*level+o.source;
    end
end

function width = readoutSupport(c,rows,t)
    speed = c.accelError*t+c.gravity*c.gyroError*t^2/2;
    position = c.accelError*t^2/2+c.gravity*c.gyroError*t^3/6;
    width = [vecnorm(rows(:,1:2),2,2),vecnorm(rows(:,3:4),2,2), ...
        abs(rows(:,5:6))]*[position;speed;c.gyroError*t;c.gyroError];
end

function [s,minimum,design,p] = synthesize(c,o,s)
    % Penalize each successor shape and input correction in scaled axes.
    % The initial shape is fixed, with no initial state cost.
    scale = c.stateScale;
    input = c.inputScale;
    p = struct('initial',scale\c.shape/scale,'lambda',c.contraction, ...
        'floor',c.shapeFloor,'ceiling',c.shapeCeiling,'terminal',eye(6));
    for i = 1:numel(s)
        p.A(:,:,i) = scale\(s(i).A*scale);
        p.G(:,:,i) = scale\(s(i).G*input);
        noise = o.correction*o.correction'/c.gamma+s(i).E*s(i).E'/c.supply;
        p.W(:,:,i) = scale\noise/scale+c.shapeReserve*eye(6);
        p.Q(:,:,i) = blkdiag((i>1)*eye(6),eye(2));
    end
    design = designJointTube(p);
    minimum = Inf;
    for i = 1:numel(s)
        shape = scale*design.X(:,:,i)*scale;
        s(i).shape = shape;
        s(i).K = input*design.K(:,:,i)/scale;
        closed = s(i).A+s(i).G*s(i).K;
        % Project the actual support before the next shape enclosure.
        propagated = closed*shape*closed'/c.contraction ...
            +o.correction*o.correction'/c.gamma;
        support = s(i).support;
        s(i).coefficient = @(rows,variance) sqrt(sum((rows*propagated).*rows,2) ...
            +support(rows).^2/c.supply+variance/c.gamma);
        axes = eye(4,6);
        s(i).axisScale = s(i).coefficient(axes,observerVariance(o));
        image = [closed*shape,o.correction,s(i).E];
        supply = blkdiag(c.contraction*shape,c.gamma*eye(6),c.supply*eye(6));
        shape = scale*design.X(:,:,i+1)*scale;
        s(i).next = shape;
        minimum = min(minimum,min(eig([supply,image';image,shape])));
    end
    assert(minimum>0);
end

function plan = solveTube(c,o,s,start,measured,level,previous,track)
    % A frame always has two stages. Its last stage after a shift is coast.
    count = numel(s)-start+1;
    weights = pcbfSlackWeights(numel(s));
    % Freeze each row and its budget before creating any decision variables.
    rows = zeros(4*count,6);
    pathLoss = zeros(4,count);
    for j = 1:count
        [rows(4*j-3:4*j,:),pathLoss(:,j)] = innovationPathProjection( ...
            s(start:start+j-1),o,level,eye(4,6),observerVariance(o));
    end
    nominal = c.inputScale*sdpvar(2,count,'full');
    % Substitute the nominal dynamics to avoid redundant equality rows.
    nodes = cell(1,count+1);
    nodes{1} = c.stateScale*sdpvar(6,1);
    for j = 1:count
        step = s(start+j-1);
        nodes{j+1} = step.A*nodes{j}+step.G*nominal(:,j);
    end
    center = [nodes{:}];
    radius = sdpvar(1,count+1,'full');
    slack = max(c.margin,0.10)*sdpvar(1);
    initial = chol(s(start).shape,'lower')\(measured-center(:,1));
    offset = reshape(rows*(measured-center(:,1)),4,count);
    pathCenter = center(1:4,2:end)+offset;
    constraints = [slack>=0, norm([initial;sqrt(c.gamma*level)])<=radius(1), ...
        radius<=2, abs(center(:))<=2];
    last = previous;
    prior = zeros(2,1);
    frame = @(i) eye(4,6)*o.transition^(i-1)*track;
    limit = repelem([c.rangeLimitM-c.h*c.relativeSpeedLimitMps; ...
        c.relativeSpeedLimitMps-c.h*c.gravity]/sqrt(2),2);
    estimate = frame(start)-measured(1:4);
    loss = sqrt(level*observerVariance(o))+gyroAllowance(c,start);
    assert(all(abs(estimate)+loss<=limit),'Current sensing bounds exceeded.');
    curvatureM = c.gravity*c.h^2/2;
    endpoints = cell(1,count+1);
    endpoints{1} = estimate(1)-loss(1);
    for j = 1:count
        i = start+j-1;
        step = s(i);
        delta = sqrt(diag(step.K*step.shape*step.K'))*radius(j);
        supply = sqrt(c.supply+c.gamma*o.source);
        constraints = [constraints, ...
            norm([sqrt(c.contraction)*radius(j);supply])<=radius(j+1), ...
            nominal(:,j)-delta>=c.commandMin(:,i), ...
            nominal(:,j)+delta<=c.commandMax(:,i), ...
            abs(nominal(:,j)-last)+prior+delta<=c.commandStep]; %#ok<AGROW>
        last = nominal(:,j);
        prior = delta;
        % Reuse each node for both adjacent clearances and the sensing test.
        if j>1
            constraints = [constraints, abs(estimate)+loss<=limit]; %#ok<AGROW>
        end
        estimate = frame(i+1)-pathCenter(:,j);
        loss = pathLoss(:,j)+gyroAllowance(c,i+1);
        endpoints{j+1} = estimate(1)-loss(1);
        demand = c.support+c.margin-weights(j)*slack;
        constraints = [constraints,pcbfHoldCone(endpoints{j}-demand, ...
            endpoints{j+1}-demand,curvatureM)]; %#ok<AGROW>
    end
    constraints = [constraints,abs(last)+prior<=c.commandStep, ...
        endpoints{end}>=c.terminalSupportM+c.margin];
    status = optimize(constraints,slack,sdpsettings('solver','sedumi','verbose',0));
    assert(status.problem==0,'jointTube:predict','%s',status.info);
    % Compare both signs of every path row with the joint tube on this plan.
    tubeGain = [s(start:end).axisScale].*value(radius(2:end))-abs(value(offset))-pathLoss;
    assert(all(tubeGain>=-1e-8,'all'),'A path projection weakened the tube bound.');
    firstCenter = value(center(:,2))+(s(start).A+s(start).G*s(start).K) ...
        *(measured-value(center(:,1)));
    % Independently evaluate the worst time on each active hold. The terminal
    % continuation has zero shortfall and the same fixed-horizon weights.
    projectionM = value([endpoints{:}]);
    [clearanceM,lossM] = pcbfHoldClearance(projectionM(1:end-1),projectionM(2:end), ...
        c.support,curvatureM);
    activeShortfallM = max((c.margin-clearanceM)./weights(1:count)');
    assert(abs(max(0,activeShortfallM)-value(slack))<1e-7,'Hold cone and minimum disagree.');
    plan = struct('slackM',max(0,value(slack)),'z',value(center), ...
        'nominal',value(nominal),'radius',value(radius),'lastProjectionM',projectionM(end), ...
        'projectionM',projectionM,'clearanceM',clearanceM,'interpolationLossM',lossM, ...
        'activeShortfallM',activeShortfallM, ...
        'firstCenter',firstCenter,'firstLoss',pathLoss(:,1),'pathCenter',value(pathCenter), ...
        'pathLoss',pathLoss,'tubeGain',tubeGain);
end

function variance = observerVariance(o)
    variance = repelem(diag(o.P(1:2,1:2)),2);
end

function loss = gyroAllowance(c,i)
    rotation = min(2,(i-1)*c.h*c.gyroError);
    loss = repelem([c.rangeLimitM;c.relativeSpeedLimitMps]*rotation,2);
end

function [result,audit] = replay(c,o,s,plan,sign,domain,auditFrames)
    audit = table();
    % Physical state, observer in body axes, IMU increments, level,
    % discounted innovation energy and independent forced open-loop response.
    noise = sign*[0.6*c.accelError;-0.8*c.accelError;c.gyroError];
    velocity = [c.initialSpeed+sign*0.005;0];
    initial = [c.rangeM;0;c.targetMps-c.initialSpeed;0;0;0];
    x = [zeros(3,1);velocity;-noise(3);initial;zeros(5,1);c.level;zeros(7,1)];
    prior = c.previous;
    initialSlackM = plan.slackM;
    for i = 1:2
        step = s(i);
        x(19:25) = 0;
        t = (i-1)*c.h;
        before = inspect(x,t,i-1,c,o,initial,velocity,noise,sign);
        if i==2
            oldMargin = plan.radius(2)^2-quadratic(before.measured-plan.z(:,2), ...
                step.shape)-c.gamma*x(18);
            % Keep the old nominal suffix fixed while conditioning on the
            % realized prefix. Compare both signs before reoptimization.
            [rows,loss] = innovationPathProjection(step,o,x(18),eye(4,6),observerVariance(o));
            shifted = plan.z(1:4,3)+rows*(before.measured-plan.z(:,2));
            shiftGain = plan.pathLoss(:,2)-abs(shifted-plan.pathCenter(:,2))-loss;
            assert(all(shiftGain>=-1e-8),'A shifted path projection weakened.');
            clock = tic;
            plan = solveTube(c,o,s,i,before.measured,x(18),prior,initial);
            inheritedS = toc(clock);
            if auditFrames
                audit = compareFrames(c,o,x,prior,domain,plan,inheritedS,sign,noise(3));
            end
        else
            oldMargin = NaN;
            shiftGain = NaN(4,1);
        end
        error = before.measured-plan.z(:,1);
        command = plan.nominal(:,1)+step.K*error;
        startLevel = x(18);
        energy = quadratic(error,step.shape);
        field = @(time,state) dynamics(time,state,command,noise,c,o,sign);
        dt = c.h/c.substeps;
        minGap = c.rangeM+sign*0.006+c.targetMps*t-x(1)-c.support;
        for j = 0:c.substeps-1
            k1 = field(t,x);
            k2 = field(t+dt/2,x+dt*k1/2);
            k3 = field(t+dt/2,x+dt*k2/2);
            k4 = field(t+dt,x+dt*k3);
            x = x+dt*(k1+2*k2+2*k3+k4)/6;
            t = t+dt;
            minGap = min(minGap,c.rangeM+sign*0.006+c.targetMps*t-x(1)-c.support);
        end
        after = inspect(x,t,i,c,o,initial,velocity,noise,sign);
        nextError = after.measured-plan.z(:,2);
        nextEnergy = quadratic(nextError,step.next);
        % For both signs the common gyro allowance cancels. Check the
        % three bounds in order, including the command used by the SOCP.
        gain = plan.tubeGain(:,1);
        assert(norm(plan.firstCenter-step.A*before.measured-step.G*command,Inf)<1e-8);
        reserve = plan.firstLoss-abs(after.measured(1:4)-plan.pathCenter(:,1)) ...
            -sqrt(x(18)*observerVariance(o));
        assert(all(reserve>=-1e-8),'The next observer bound weakened a projection.');
        innovation = x(19);
        response = x(20:25);
        force = after.actual-step.A*before.actual-step.G*command;
        residual = force+after.eta-step.A*before.eta+step.past*before.zeta;
        predicted = (step.A+step.G*step.K)*error-o.projection*response+residual;
        verifyActuation(c,i,command,prior);
        assert(norm(force,Inf)>0 && all(abs(force)<=step.box+1e-10));
        assert(norm(step.E\residual)<=1+1e-9);
        assert(abs(after.observerEnergy)<=x(18)+1e-10 && before.observerEnergy<=startLevel+1e-10);
        assert(minGap>=c.margin-plan.slackM-1e-8);
        assert(max(abs(after.zeta-o.transition*before.zeta-response))<1e-10);
        assert(min(eig(innovation*o.gram-response*response'))>=-1e-12);
        shared = response+after.rotatedError;
        joint = o.decay*startLevel+o.source;
        assert(quadratic(shared,o.gram+kron(o.P,eye(2)))<=joint+1e-10);
        assert(energy+c.gamma*startLevel<=plan.radius(1)^2+1e-8);
        tracking = c.contraction*energy+c.gamma*innovation+c.supply-nextEnergy;
        budget = joint-x(18)-innovation;
        storage = c.contraction*(energy+c.gamma*startLevel)+c.gamma*o.source ...
            +c.supply-nextEnergy-c.gamma*x(18);
        mismatch = norm(predicted-nextError,Inf);
        tube = plan.radius(2)^2-nextEnergy-c.gamma*x(18);
        result(i,:) = [i,sign,innovation,mismatch,budget,tracking,storage,tube, ...
            oldMargin,plan.slackM,minGap,norm(step.K*error), ...
            min(reserve(1:2)),min(reserve(3:4)),min(gain(1:2)),min(gain(3:4)), ...
            min(shiftGain(1:2)),min(shiftGain(3:4))]; %#ok<AGROW>
        prior = command;
    end
    [~,factor] = pcbfSlackWeights(numel(s));
    assert(plan.slackM<=factor*initialSlackM+1e-7 && norm(x(4:6))<c.targetMps);
    assert(c.rangeM+sign*0.006+c.targetMps*t-x(1)>=c.terminalSupportM+c.margin);
    result = array2table(result,'VariableNames',{'stage','noiseSign','innovation', ...
        'identityError','observerReserve','trackingReserve','jointReserve', ...
        'tubeReserve','shiftReserve','slackM','minimumSampledGapM','correction', ...
        'positionReserveM','speedReserveMps','positionGainM','speedGainMps', ...
        'shiftPositionGainM','shiftSpeedGainMps'});
end

function audit = compareFrames(c,o,x,prior,domain,plan,inheritedS,noiseSign,gyroError)
    % Fresh axes coincide with the body at this sample. No old rotation
    % error or predicted center is used to compute the fresh lower bound.
    level = x(18);
    guardM = 1e-7;  % numerical comparison only, in m
    fresh = struct('marginM',c.margin,'supportM',c.support, ...
        'projectionM',x(7)-sqrt(o.P(1,1)*level), ...
        'lowerGuardM',guardM);
    plan.upperM = max(0,plan.activeShortfallM+guardM);
    rate = x(6)+gyroError;
    solve = @() freshPlan(c,o,x(7:12),level,prior,rate,domain);
    clock = tic;
    [chosen,solvedFresh,lowerM,freshM] = selectPcbfFrame(plan,fresh,solve);
    decisionS = inheritedS+toc(clock);
    % An independent fresh solve audits every skip, outside the timed path.
    if ~solvedFresh
        reference = solve();
        freshM = reference.slackM;
    end
    inheritedM = plan.slackM;
    chosenM = chosen.slackM;
    assert(lowerM<=freshM+guardM && abs(chosenM-min(inheritedM,freshM))<=guardM);
    audit = table(noiseSign,inheritedM,lowerM,freshM,chosenM,solvedFresh,inheritedS,decisionS);
end

function plan = freshPlan(c,o,track,level,prior,rate,domain)
    % Propagate the initial speed disk through the executed hold and
    % account for the new axes. Project the fixed target course into them.
    c.velocityRadius = c.velocityRadius+c.gravity*c.h+c.initialSpeed*domain.yawRad;
    c.initialRateBound = c.gyroError+domain.yawAccelRadps2*c.h;
    c.targetProjectionMps = c.targetMps*cos(domain.yawRad);
    c.level = level;
    c.cone = min(c.cone,0.10);
    s = heldModels(c,o);
    s = synthesize(c,o,s);
    plan = solveTube(c,o,s,1,[zeros(5,1);rate],level,prior,track);
end

function verifyActuation(c,i,command,prior)
    assert(all(command>=c.commandMin(:,i)-1e-8 & command<=c.commandMax(:,i)+1e-8));
    assert(all(abs(command-prior)<=c.commandStep+1e-8));
    if i==2
        assert(all(abs(command)<=c.commandStep+1e-8));
    end
end

function f = inspect(x,t,i,c,o,initial,velocity,noise,sign)
    fullRotation = kron(eye(3),rotation(x(17)));
    mapped = fullRotation*x(7:12);
    extrapolated = o.transition^i*initial;
    readout = [x(13:17);x(6)+noise(3)];
    f.measured = [extrapolated(1:4)-mapped(1:4);readout(5:6)];
    f.actual = [x(1:2)-velocity*t;rotation(x(3))*x(4:5)-velocity;x([3,6])];
    f.eta = readout-f.actual;
    f.zeta = mapped+[x(13:16);0;0]-extrapolated;
    rho = relativePosition(t,x,c,sign);
    relative = rotation(-x(3))*[c.targetMps;0]-x(4:5);
    error = [rho;relative;0;0]-x(7:12);
    f.rotatedError = fullRotation*error;
    f.observerEnergy = error'*kron(o.W,eye(2))*error;
    assert(norm(f.measured-readout+o.projection*f.zeta,Inf)<1e-10);
end

function dx = dynamics(t,x,u,noise,c,o,sign)
    body = nonlinearBicycleModel.fialaDerivative(x(1:6),u,c.plant);
    accel = body(4:5)+x(6)*[-x(5);x(4)]+noise(1:2);
    rate = x(6)+noise(3);
    rho = relativePosition(t,x,c,sign);
    nu = rho+sign*c.radarErrorM*[0.6;-0.8]-x(7:8);
    n = diag(ones(4,1),2);
    correction = kron(o.K,nu);
    estimate = (n-rate*kron(eye(3),[0,-1;1,0]))*x(7:12) ...
        +[0;0;-accel;0;0]+correction;
    imu = [x(15:16);rotation(x(17))*accel;rate];
    d = c.gyroError*vecnorm(reshape(x(7:12),2,3))'+[0;c.accelError;0];
    forcing = min(c.radarErrorM^2+d'*d,o.forcing);
    level = -c.alpha*x(18)+forcing-nu'*nu;
    energy = -c.alpha*x(19)+nu'*nu;
    response = n*x(20:25)+kron(o.K,rotation(x(17))*nu);
    dx = [body;estimate;imu;level;energy;response];
end

function rho = relativePosition(t,x,c,sign)
    target = [c.rangeM+c.targetMps*t;0]+sign*[0.006;0.003];
    rho = rotation(-x(3))*(target-x(1:2));
end

function value = quadratic(error,shape)
    value = error'*(shape\error);
end

function r = rotation(angle)
    r = [cos(angle),-sin(angle);sin(angle),cos(angle)];
end
