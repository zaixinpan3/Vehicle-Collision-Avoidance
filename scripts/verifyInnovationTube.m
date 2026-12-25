function report = verifyInnovationTube()
%verifyInnovationTube Joint observer and vehicle checks, independent of runtime.
% A constant-velocity target and the two held Fiala models use SI units.
% Solve for both gains, optimize a tube, propagate one measured hold and
% solve again without giving the optimizer the old nominal decisions.
    c = innovationTubeConfig();
    o = observerData(c);
    [stages,domain] = heldModels(c,o);
    [stages,minimumEigenvalue] = synthesize(c,o,stages);
    first = solveTube(c,o,stages,1,zeros(6,1),c.level,c.previous);
    checks = [replay(c,o,stages,first,-1);replay(c,o,stages,first,1)];
    report = struct('checks',checks,'observer',o,'stages',stages,'domain',domain, ...
        'minimumEigenvalue',minimumEigenvalue,'first',first);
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
    % The symmetric tire friction circles bound both accelerations by g.
    dv = c.velocityRadius+g*t;
    yaw = c.gyroError*t+g*t^2/2;
    rate = c.gyroError+g*t;
    lower = c.initialSpeed*cos(yaw)-dv;
    lateral = c.initialSpeed*sin(yaw)+dv;
    assert(yaw<c.angleBound && rate<c.rateBound && lower>5.4);
    assert(atan((lateral+rate)/lower)+max(c.commandMax(1,:))<pi/2);
    % The force bounds give entry for every admissible command sequence.
    energy = hypot(c.initialSpeed+dv,rate);
    transverse = hypot(lateral,rate);
    edge = sqrt(2)*c.cone;
    force = nonlinearBicycleModel.tireForces(atan(edge)*ones(2,1),0,c.plant);
    decay = (2*min(abs(force))/(edge*c.plant.vehicle.m)-c.targetMps^2/2)/c.targetMps;
    assert(decay>0 && energy<c.targetMps && transverse<c.cone*lower);
    lengthM = c.plant.vehicle.length;
    widthM = c.plant.vehicle.width;
    cornerM = hypot(lengthM,widthM)/2;
    assert(2*cornerM<=c.support && yaw+transverse/decay<c.terminalYawRad);
    assert(cornerM+(lengthM+widthM*sin(c.terminalYawRad))/2<=c.terminalSupportM);
    domain = struct('energyMps',energy,'transverseMps',transverse,'decayPerS',decay);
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
        s(i).G = b*[0,g; g*center/2,0; g*center/2,0];
        angle = c.commandMax(1,i);
        spread = max(abs([c.commandMin(2,i),c.commandMax(2,i)]-center));
        % Rotation loss, front longitudinal force and saturation of both tires.
        dx = g*(c.angleBound+angle/2);
        dy = g*(c.angleBound+sqrt(1-c.commandMax(2,i)^2)+spread*angle/2+angle^3/12);
        s(i).residual = [dx;dy;dy];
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

function [s,minimum] = synthesize(c,o,s)
    % Normalize coordinates and eliminate constant diagonal blocks by Schur
    % complement. Sum squared margins for state rows and input rows.
    scale = c.stateScale;
    input = c.inputScale;
    x = {scale\c.shape/scale,sdpvar(6),sdpvar(6)};
    y = {sdpvar(2,6,'full'),sdpvar(2,6,'full')};
    constraints = [];
    cost = 0;
    for i = 1:2
        l = scale\(s(i).A*scale*x{i}+s(i).G*input*y{i});
        noise = o.correction*o.correction'/c.gamma+s(i).E*s(i).E'/c.supply;
        t = sdpvar(2);
        constraints = [constraints, [t,y{i};y{i}',x{i}]>=0, ...
            [c.contraction*x{i},l';l,x{i+1}-scale\noise/scale]>=0]; %#ok<AGROW>
        cost = cost+trace(x{i+1})+trace(t);
    end
    status = optimize(constraints,cost,sdpsettings('solver','sedumi','verbose',0));
    assert(status.problem==0,'jointTube:design','%s',status.info);
    % Certify the recovered gains independently with strict numerical reserve.
    minimum = Inf;
    shape = c.shape;
    for i = 1:2
        s(i).shape = shape;
        s(i).K = input*(value(y{i})/value(x{i}))/scale;
        closed = s(i).A+s(i).G*s(i).K;
        % Project the actual support before the next shape enclosure.
        propagated = closed*shape*closed'/c.contraction ...
            +o.correction*o.correction'/c.gamma;
        support = s(i).support;
        s(i).coefficient = @(rows,variance) sqrt(sum((rows*propagated).*rows,2) ...
            +support(rows).^2/c.supply+variance/c.gamma);
        axes = eye(4,6);
        s(i).axisScale = s(i).coefficient(axes,observerVariance(o));
        s(i).axisResidual = support(axes);
        s(i).axisInnovation = sqrt(sum(o.correction(1:4,:).^2,2)+observerVariance(o));
        image = [closed*shape,o.correction,s(i).E];
        supply = blkdiag(c.contraction*shape,c.gamma*eye(6),c.supply*eye(6));
        shape = image/supply*image'+1e-5*scale^2;
        shape = (shape+shape')/2;
        s(i).next = shape;
        minimum = min(minimum,min(eig([supply,image';image,shape])));
    end
    assert(minimum>0);
end

function plan = solveTube(c,o,s,start,measured,level,previous)
    % A frame always has two stages. Its last stage after a shift is coast.
    count = numel(s)-start+1;
    weights = pcbfSlackWeights(numel(s));
    center = sdpvar(6,count+1,'full');
    nominal = sdpvar(2,count,'full');
    radius = sdpvar(1,count+1,'full');
    slack = sdpvar(1);
    initial = chol(s(start).shape,'lower')\(measured-center(:,1));
    constraints = [slack>=0, norm([initial;sqrt(c.gamma*level)])<=radius(1), ...
        radius<=2, abs(center(:))<=2];
    last = previous;
    prior = zeros(2,1);
    speed = c.targetMps-c.initialSpeed;
    frame = @(i) [c.rangeM+speed*(i-1)*c.h;0;speed;0];
    limit = repelem([c.rangeLimitM-c.h*c.relativeSpeedLimitMps; ...
        c.relativeSpeedLimitMps-c.h*c.gravity]/sqrt(2),2);
    estimate = frame(start)-measured(1:4);
    loss = sqrt(level*observerVariance(o))+gyroAllowance(c,start);
    assert(all(abs(estimate)+loss<=limit),'Current sensing bounds exceeded.');
    for j = 1:count
        i = start+j-1;
        step = s(i);
        delta = sqrt(diag(step.K*step.shape*step.K'))*radius(j);
        supply = sqrt(c.supply+c.gamma*o.source);
        constraints = [constraints, ...
            center(:,j+1)==step.A*center(:,j)+step.G*nominal(:,j), ...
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
        left = estimate(1)-loss(1);
        if j==1
            % The actual command is affine in this candidate's free center.
            command = nominal(:,1)+step.K*(measured-center(:,1));
            firstCenter = step.A*measured+step.G*command;
            firstLoss = conditionalLoss(step,o,level);
            estimate = frame(i+1)-firstCenter(1:4);
            loss = firstLoss+gyroAllowance(c,i+1);
        else
            estimate = frame(i+1)-center(1:4,j+1);
            loss = step.axisScale*radius(j+1)+gyroAllowance(c,i+1);
        end
        right = estimate(1)-loss(1);
        demand = c.support+c.margin+c.gravity*c.h^2/8;
        constraints = [constraints, [left;right]>=demand-weights(j)*slack]; %#ok<AGROW>
    end
    constraints = [constraints,abs(last)+prior<=c.commandStep,right>=c.terminalSupportM+c.margin];
    status = optimize(constraints,slack,sdpsettings('solver','sedumi','verbose',0));
    assert(status.problem==0,'jointTube:predict','%s',status.info);
    plan = struct('slackM',value(slack),'z',value(center), ...
        'nominal',value(nominal),'radius',value(radius),'lastProjectionM',value(right), ...
        'firstCenter',value(firstCenter),'firstLoss',firstLoss);
end

function loss = conditionalLoss(step,o,level)
    loss = step.axisResidual+step.axisInnovation*sqrt(o.decay*level+o.source);
end

function variance = observerVariance(o)
    variance = repelem(diag(o.P(1:2,1:2)),2);
end

function loss = gyroAllowance(c,i)
    rotation = min(2,(i-1)*c.h*c.gyroError);
    loss = repelem([c.rangeLimitM;c.relativeSpeedLimitMps]*rotation,2);
end

function result = replay(c,o,s,plan,sign)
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
            % The old second prediction becomes conditional after the shift.
            gain = conditioningGain(step,o,plan,2,before.measured,x(18));
            assert(all(gain>=-1e-8),'Conditioning weakened a shifted projection.');
            plan = solveTube(c,o,s,i,before.measured,x(18),prior);
        else
            oldMargin = NaN;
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
        gain = conditioningGain(step,o,plan,1,before.measured,startLevel);
        assert(all(gain>=-1e-8),'Conditioning weakened a tube projection.');
        assert(norm(plan.firstCenter-step.A*before.measured-step.G*command,Inf)<1e-8);
        reserve = plan.firstLoss-abs(after.measured(1:4)-plan.firstCenter(1:4)) ...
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
            min(reserve(1:2)),min(reserve(3:4)),min(gain(1:2)),min(gain(3:4))]; %#ok<AGROW>
        prior = command;
    end
    [~,factor] = pcbfSlackWeights(numel(s));
    assert(plan.slackM<=factor*initialSlackM+1e-7 && norm(x(4:6))<c.targetMps);
    assert(c.rangeM+sign*0.006+c.targetMps*t-x(1)>=c.terminalSupportM+c.margin);
    result = array2table(result,'VariableNames',{'stage','noiseSign','innovation', ...
        'identityError','observerReserve','trackingReserve','jointReserve', ...
        'tubeReserve','shiftReserve','slackM','minimumSampledGapM','correction', ...
        'positionReserveM','speedReserveMps','positionGainM','speedGainMps'});
end

function gain = conditioningGain(step,o,plan,j,measured,level)
    offset = (step.A+step.G*step.K)*(measured-plan.z(:,j));
    gain = step.axisScale*plan.radius(j+1)-abs(offset(1:4))-conditionalLoss(step,o,level);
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
