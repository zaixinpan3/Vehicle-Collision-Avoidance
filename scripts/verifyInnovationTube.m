function report = verifyInnovationTube(c)
%verifyInnovationTube Offline comparison of finite-interval gain and supply matrices.
% These six-coordinate matrices are for the synthesis study only.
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
    report = struct('observer',o,'stages',stages,'domain',domain, ...
        'minimumEigenvalue',minimumEigenvalue,'design',design,'problem',problem);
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
    % The target in this straight replay is aligned with the longitudinal axis.
    targetSupportM = pcbfFootprintSupport(-1,c.targetLengthM/2,c.targetWidthM/2,0,0);
    support = @(angleRad) pcbfFootprintSupport(1,v.length/2,v.width/2,0,angleRad)+targetSupportM;
    holdSupportM = support(c.angleBound);
    coastSupportM = support(c.terminalYawRad);
    assert(c.support>=holdSupportM && c.terminalSupportM>=coastSupportM, ...
        'jointTube:footprint','The hold or coast allowance misses a rectangle projection.');
    domain = struct('energyMps',energy,'transverseMps',transverse,'decayPerS',decay, ...
        'yawAccelRadps2',yawAccel,'yawRad',yaw,'targetSupportM',targetSupportM, ...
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
