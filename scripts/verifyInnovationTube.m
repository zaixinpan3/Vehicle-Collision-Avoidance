function report = verifyInnovationTube(c)
%verifyInnovationTube Reoptimize through a prescribed handoff on a Fiala vehicle.
% The two noise histories share their first decision. Each later sample uses
% one solve after updating the observer correction and target forecasts.
    if nargin==0
        c = innovationTubeConfig();
    end
    count = numel(c.ratioCenter);
    assert(count>=1 && isequal(size(c.commandMin),[2,count]) ...
        && isequal(size(c.commandMax),[2,count]),'Inconsistent maneuver length.');
    % The residual bounds use nonnegative steering and nonpositive ratios.
    assert(all(c.commandMin<=c.commandMax,'all') && all(c.commandMin(1,:)>=0) ...
        && all(c.commandMin(2,:)>=-1) && all(c.commandMax(2,:)<=0));
    o = observerData(c);
    [stages,domain] = heldModels(c,o);
    [stages,minimumEigenvalue,design,problem] = synthesize(c,o,stages);
    track = [c.rangeM;0;c.targetMps-c.initialSpeed;0;0;0];
    o.track = track;
    % This synthetic trajectory has its own separately checked continuation.
    stages(end).entryRows = @replayEntryRows;
    [stages,heading] = updateGeometry(c,o,stages,1,track,c.level,zeros(2,1),0);
    first = solvePcbfSuffix(c,o,stages,1,zeros(6,1),c.level,c.previous);
    [negative,stopNegative] = replay(c,o,stages,first,-1);
    [positive,stopPositive] = replay(c,o,stages,first,1);
    checks = [negative;positive];
    report = struct('checks',checks,'observer',o,'stages',stages,'domain',domain, ...
        'minimumEigenvalue',minimumEigenvalue,'first',first,'design',design,'problem',problem, ...
        'handoff',[stopNegative;stopPositive],'heading',heading);
end

function rows = replayEntryRows(c,node)
    % The straight, faster target in this fixture admits neutral coasting.
    % Its energy and support checks are in heldModels, outside the optimizer.
    rows = [abs(node.last)+node.spread<=c.commandStep, ...
        node.estimate(1)-node.loss(1)>=c.terminalSupportM+c.margin];
end

function [s,heading] = updateGeometry(c,o,s,start,track,level,velocityIncrement,thetaRad)
    % The replay has an initial velocity disk and IMU increments. Transport
    % them to current body axes to obtain a covered velocity disk in m/s.
    timeS = (start-1)*c.h;
    rotationLoss = min(2,c.gyroError*timeS);
    speedMps = c.initialSpeed+complex(velocityIncrement(1),velocityIncrement(2));
    phasor = exp(1i*thetaRad);
    bodyMps = conj(phasor)*speedMps;
    radiusMps = c.velocityRadius+c.accelError*timeS ...
        +c.gravity*c.gyroError*timeS^2/2+rotationLoss*abs(speedMps);
    shape = level*((o.P+o.P')/2);
    state = complex(track(1:2:end),track(2:2:end));
    heading = pcbfTargetHeading(bodyMps,radiusMps,state(2),state(3), ...
        shape,c.plant.target.rearAxleDistance);
    slipRad = [];
    if c.constantSideslipCertified
        slipRad = heading.sideslipIntervalRad;
    end
    % Constant target translation in this replay has zero jerk. Rotate the
    % forecast back to the common axes and include the yaw integration error.
    leadS = (0:numel(s)-start+1)'*c.h;
    rows = [zeros(size(leadS)),ones(size(leadS)),leadS];
    forecastMps = phasor*(bodyMps+rows*state);
    errorMps = radiusMps+sqrt(max(0,sum((rows*shape).*rows,2))) ...
        +rotationLoss*abs(forecastMps);
    for i = start:numel(s)
        nodes = (i-start+1):(i-start+2);
        g = pcbfTargetHold(c,1,forecastMps(nodes).',errorMps(nodes).',slipRad,c.gravity,0);
        if start>1 && c.constantSideslipCertified
            % Both forecasts cover the same physical endpoint or hold.
            old = s(i).geometry;
            g.supportM = min(old.supportM,g.supportM);
            g.savingM = max(old.savingM,g.savingM);
            g.gamma = min(old.gamma,g.gamma);
            g.extraCurvatureM = min(old.extraCurvatureM,g.extraCurvatureM);
        end
        s(i).geometry = g;
    end
end

function o = observerData(c)
    % 4W + N'W + WN = H'H. Q = I covers the three disturbance channels.
    n = diag(ones(2,1),1);
    h = [1,0,0];
    o.W = [64,-16,4;-16,8,-3;4,-3,1.5]/256;
    o.P = o.W\eye(3);
    o.K = o.P*h';
    o.variance = repelem(diag(o.P(1:2,1:2)),2);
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
    count = numel(c.ratioCenter);
    t = count*h;
    % Friction circles and the maximum positive-speed road load cover
    % the maneuver, including the asymmetric default vehicle.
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
    % Check the neutral continuation used only for this straight replay.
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
    % All holds share the model yaw interval and the same normal.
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
    s = repmat(struct('A',a),1,count);
    for i = 1:count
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
    end
    s = updateCorrections(c,o,s,1,c.level,zeros(6,1));
    for i = 1:count
        % Design the gain using the initial enclosure for each hold.
        s(i).E = sqrt(6)*diag(s(i).support(eye(6)));
    end
end

function s = updateCorrections(c,o,s,start,level,zeta)
    % The unobserved correction has zero width at the current time. Its
    % Gramian grows with lead time, while the observed prefix shifts the center.
    gram = zeros(6);
    for i = start:numel(s)
        a = s(i).A;
        past = s(i).past;
        box = s(i).box;
        s(i).residualCenter = past*zeta;
        shape = level*past*gram*past';
        s(i).support = @(rows) abs(rows)*box+readoutSupport(c,rows,i*c.h) ...
            +readoutSupport(c,-rows*a,(i-1)*c.h)+sqrt(max(0,sum((rows*shape).*rows,2)));
        zeta = o.transition*zeta;
        gram = o.transition*gram*o.transition'/o.decay+o.gram;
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
        s(i).axisScale = s(i).coefficient(axes,o.variance);
        image = [closed*shape,o.correction,s(i).E];
        supply = blkdiag(c.contraction*shape,c.gamma*eye(6),c.supply*eye(6));
        shape = scale*design.X(:,:,i+1)*scale;
        s(i).next = shape;
        minimum = min(minimum,min(eig([supply,image';image,shape])));
    end
    assert(minimum>0);
end

function [result,handoff] = replay(c,o,s,plan,sign)
    % Physical state, observer in body axes, IMU increments, level,
    % discounted innovation energy and independent forced open-loop response.
    noise = sign*[0.6*c.accelError;-0.8*c.accelError;c.gyroError];
    velocity = [c.initialSpeed+sign*0.005;0];
    initial = o.track;
    x = [zeros(3,1);velocity;-noise(3);initial;zeros(5,1);c.level;zeros(7,1)];
    prior = c.previous;
    count = numel(s);
    % The simulated straight target has zero heading. Preserve any extra
    % allowance in the baseline ego support when reporting sampled gaps.
    sampledSupportM = c.support;
    if c.constantSideslipCertified
        sampledSupportM = c.support-hypot(c.targetLengthM,c.targetWidthM)/2+c.targetLengthM/2;
    end
    for i = 1:count
        x(19:25) = 0;
        t = (i-1)*c.h;
        before = inspect(x,t,i-1,c,o,initial,velocity,noise,sign);
        oldMargin = NaN;
        shiftGain = NaN(4,1);
        tailBoundM = NaN;
        if i>1
            % Retain the previous solution only for independent checks.
            old = plan;
            s = updateCorrections(c,o,s,i,x(18),before.zeta);
            s = updateGeometry(c,o,s,i,x(7:12),x(18),x(15:16),x(17));
            plan = solvePcbfSuffix(c,o,s,i,before.measured,x(18),prior);
            oldMargin = old.radius(2)^2-quadratic(before.measured-old.z(:,2), ...
                s(i).shape)-c.gamma*x(18);
            shiftGain = checkSuffix(s(i:end),o,x(18),before.measured,old);
            tailClearanceM = min(old.clearanceM(2:end));
            tailBoundM = max(0,c.margin-tailClearanceM);
            assert(plan.minimumClearanceM>=tailClearanceM-1e-7 ...
                && tailBoundM<=old.slackM+1e-7);
        end
        step = s(i);
        error = before.measured-plan.z(:,1);
        command = plan.command;
        startLevel = x(18);
        energy = quadratic(error,step.shape);
        field = @(time,state) dynamics(time,state,command,noise,c,o,sign);
        dt = c.h/c.substeps;
        minGap = c.rangeM+sign*0.006+c.targetMps*t-x(1)-sampledSupportM;
        for j = 0:c.substeps-1
            k1 = field(t,x);
            k2 = field(t+dt/2,x+dt*k1/2);
            k3 = field(t+dt/2,x+dt*k2/2);
            k4 = field(t+dt,x+dt*k3);
            x = x+dt*(k1+2*k2+2*k3+k4)/6;
            t = t+dt;
            minGap = min(minGap,c.rangeM+sign*0.006+c.targetMps*t-x(1)-sampledSupportM);
        end
        after = inspect(x,t,i,c,o,initial,velocity,noise,sign);
        nextError = after.measured-plan.z(:,2);
        nextEnergy = quadratic(nextError,step.next);
        % For both signs the common gyro allowance cancels. Check the
        % three bounds in order, including the command used by the SOCP.
        gain = plan.tubeGain(:,1);
        assert(norm(plan.firstCenter-step.A*before.measured-step.G*command,Inf)<1e-8);
        reserve = plan.firstLoss-abs(after.measured(1:4)-plan.pathCenter(:,1)) ...
            -sqrt(x(18)*o.variance);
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
        assert(minGap>=plan.minimumClearanceM-1e-7);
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
        result(i,:) = [i,sign,size(plan.nominal,2),tailBoundM,innovation,mismatch,budget,tracking,storage,tube, ...
            oldMargin,plan.slackM,minGap,norm(step.K*error), ...
            min(reserve(1:2)),min(reserve(3:4)),min(gain(1:2)),min(gain(3:4)), ...
            min(shiftGain(1:2)),min(shiftGain(3:4))]; %#ok<AGROW>
        prior = command;
    end
    % At handoff the last command can reach zero. No further solve or
    % measurement is required by the terminal law.
    dc = sqrt(c.plant.vehicle.Iz/c.plant.vehicle.m);
    energyMps = norm([x(4:5);dc*x(6)]);
    reserveM = c.rangeM+sign*0.006+c.targetMps*t-x(1)-c.terminalSupportM-c.margin;
    assert(reserveM>=0 && energyMps<=c.targetProjectionMps && all(abs(prior)<=c.commandStep+1e-8));
    handoff = table(sign,t,reserveM,energyMps,'VariableNames', ...
        {'noiseSign','timeS','reserveM','energyMps'});
    result = array2table(result,'VariableNames',{'stage','noiseSign','remainingHolds', ...
        'tailBoundM','innovation', ...
        'identityError','observerReserve','trackingReserve','jointReserve', ...
        'tubeReserve','shiftReserve','slackM','minimumSampledGapM','correction', ...
        'positionReserveM','speedReserveMps','positionGainM','speedGainMps', ...
        'shiftPositionGainM','shiftSpeedGainMps'});
end

function gain = checkSuffix(stages,o,level,measured,old)
    % Node two of the previous plan is now measured. Check both signs
    % of every later position and velocity row with the old centers.
    gain = Inf(4,1);
    for j = 1:numel(stages)
        [rows,loss,shift] = innovationPathProjection(stages(1:j),o,level,eye(4,6),o.variance);
        center = old.z(1:4,j+2)+rows*(measured-old.z(:,2))+shift;
        gain = min(gain,old.pathLoss(:,j+1)-abs(center-old.pathCenter(:,j+1))-loss);
    end
    assert(all(gain>=-1e-8),'A conditional projection weakened on the remaining interval.');
end

function verifyActuation(c,i,command,prior)
    assert(all(command>=c.commandMin(:,i)-1e-8 & command<=c.commandMax(:,i)+1e-8));
    assert(all(abs(command-prior)<=c.commandStep+1e-8));
    if i==numel(c.ratioCenter)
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
