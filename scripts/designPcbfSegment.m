function d = designPcbfSegment(c,cfg)
%designPcbfSegment Certify one continuous relative feedback for every arc.
% Coordinates below are deviations from a straight trim in current ego axes.
% The controller uses the same maps for every prediction and the diagonal.
    arguments
        c (1,1) struct
        cfg (1,1) struct
    end
    o = c.observer;
    r = o.flow.radar;
    h = o.sampleTime;
    validateContract(c,cfg);
    d.h = h;
    d.steps = c.steps;
    d.normal = c.normal/norm(c.normal);
    d.rateLimit = [cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
    d.levelCap = c.levelCap;
    d.readout = [c.courseErrorRad;o.yawRateError];
    speed = mean(c.speedMps);
    tires = nonlinearBicycleModel.tireParameters(cfg);
    ratio = nonlinearBicycleModel.roadLoad(speed,cfg)/sum(tires.longitudinalForceScale);
    d.trim = [c.relativePositionM;zeros(5,1);ratio];
    model = relativeEnclosure(c,cfg,d.trim);
    assert(~any(model.a(:,1:2),'all'),'pcbf:trim', ...
        'The nominal equilibrium must permit free relative translation.');
    % Nominal propagation is independent of the readout. The error
    % transition below includes feedback at every time in the segment.
    d.generator = [model.a,model.b;zeros(2,10)];
    nominal = expm(h*d.generator);
    d.phi = nominal(1:8,1:8);
    d.input = nominal(1:8,9:10);
    assert(~isfield(c,'gain'),'pcbf:gain','Supply the operating domain without a gain override.');
    scale = diag(c.halfWidth);
    d.gain = feedbackGain(model,r.alpha,scale);
    closed = model.a+model.b*d.gain;
    noise = d.gain(:,5:6)*diag(d.readout);
    % Keep individual box columns for projections. The joint LMI uses
    % the Euclidean enclosure of the same pointwise residual.
    box = [diag(model.w),model.b*noise];
    box = box(:,any(box~=0,1));
    residual = size(box,2)*(box*box');
    innovation = model.d*model.d';
    % nu is normalized by sqrt(chi), so the radar supply is at most alpha.
    d.gamma = 0.25/c.levelCap;
    d.sigma = 0.99*(1-d.gamma)*r.alpha;
    source = -expm1(-r.alpha*h);
    endLevel = 1-source*(1-d.gamma-d.sigma/r.alpha);
    assert(endLevel>0 && endLevel<1,'pcbf:budget','Invalid joint storage bound.');
    d.returnRoom = 1-sqrt(endLevel);
    d.centerRoom = d.returnRoom/sqrt(8);
    forcing = innovation/d.gamma+residual/d.sigma;
    shifted = closed+r.alpha/2*eye(8);
    d.shape = invariantShape(shifted,forcing,scale);
    d.factor = chol(d.shape,'lower')\eye(8);
    d.rateMargin = sqrt(sum((d.gain*d.shape).*d.gain,2))+sum(abs(noise),2);
    assert(all(d.rateLimit>=d.rateMargin),'pcbf:rate','The tube exceeds the rate limits.');
    d.hard = regionRows(d,model,c.halfWidth,cfg.outputFeedback.validationSubsteps);
    d.geometry = geometryBounds(c,cfg,d,model);
    n = [d.normal;zeros(6,1)];
    d.projectionM = sqrt(n'*d.shape*n+r.p(1,1)/d.gamma);
    % A single adjoint Gramian evaluates both the innovation energy
    % and the contribution from each column of the residual box.
    psi = expm(h*closed);
    gram = weightedGram(shifted',n*n',h);
    response = sum(box.*(gram*box),1);
    radarEnergy = trace(model.d'*gram*model.d);
    assert(all(response>=0) && radarEnergy>=0,'pcbf:gramian','Invalid directional energies.');
    d.first = struct('propagatedM',norm(n'*psi/d.factor), ...
        'residualM',sqrt(source/r.alpha)*sum(sqrt(response)), ...
        'innovationM',sqrt(radarEnergy+r.p(1,1)),'source',source);
    assert(all(isfinite([d.first.propagatedM,d.first.residualM,d.first.innovationM])), ...
        'pcbf:gramian','Invalid continuous projection factors.');
    d.rotationM = rotationLoss(c.relativePositionM,c.halfWidth(1:2),d.normal,h*c.halfWidth(6));
    % Both endpoints on the diagonal have the same center projection.
    g = d.geometry;
    d.diagonalM = g.egoSupportM+max(pcbfProjectionRequirement( ...
        g.cornerSupportM(:,1),g.cornerSupportM(:,2)+d.rotationM,g.cornerCurvatureM));
end

function lossM = rotationLoss(centerM,halfWidthM,normal,angleRad)
    % Worst projection decrease over the box of estimated positions.
    % Rotate each vertex away from the normal, stopping at opposition.
    vertices = centerM+halfWidthM.*[1 1 -1 -1;1 -1 1 -1];
    along = normal'*vertices;
    across = [-normal(2),normal(1)]*vertices;
    angle = atan2(abs(across),along);
    turn = min(angleRad,pi-angle);
    % Difference of cosines without cancellation near zero yaw.
    lossM = max(2*hypot(along,across).*sin(turn/2).*sin(angle+turn/2));
end

function validateContract(c,cfg)
    o = c.observer;
    validateattributes(c.steps,{'double'},{'scalar','integer','positive','<=',cfg.controller.maximumHorizonSteps});
    validateattributes(c.relativePositionM,{'double'},{'size',[2 1],'real','finite'});
    validateattributes(c.normal,{'double'},{'size',[2 1],'real','finite'});
    validateattributes(c.halfWidth,{'double'},{'size',[8 1],'real','finite','positive'});
    validateattributes(c.parameterRadius,{'double'},{'size',[4 1],'real','finite','nonnegative','<',1});
    validateattributes(c.speedMps,{'double'},{'size',[1 2],'real','finite','positive'});
    validateattributes(c.courseErrorRad,{'double'},{'scalar','real','finite','nonnegative','<',pi/2});
    validateattributes(c.levelCap,{'double'},{'scalar','real','finite','>=',1});
    assert(o.sampleTime==cfg.controller.sampleTime && o.rearDistance==cfg.target.rearAxleDistance ...
        && all(cfg.vehicle.rectangleOffset==0) && norm(c.normal)>0 && isfinite(norm(c.normal)) ...
        && c.halfWidth(5)+c.courseErrorRad<pi && c.speedMps(1)<=c.speedMps(2) ...
        && c.speedMps(2)<=o.targetSpeedMax && c.speedMps(1)>o.targetAccelerationMax*o.sampleTime, ...
        'pcbf:contract','Check time, speed band, angle lift and mass-center geometry.');
    limits = [o.positionError;o.accelerationError;o.yawRateError;o.radarError];
    assert(all(limits>=cfg.outputFeedback.noiseBounds),'pcbf:noise','Sensor contract is too narrow.');
end

function model = relativeEnclosure(c,cfg,trim)
    % First eight generators represent the entrance coordinates, followed
    % by speed, true-minus-observed relative velocity, gyro and tire errors.
    o = c.observer;
    r = o.flow.radar;
    width = c.halfWidth;
    error = sqrt(c.levelCap*diag(r.p));
    center = [trim;mean(c.speedMps);zeros(7,1)];
    spread = [width;diff(c.speedMps)/2;error(2)*ones(2,1);o.yawRateError;c.parameterRadius];
    x = nrmmSet(center,diag(spread));
    vx = x(9)*cos(x(5))-x(3)-x(10);
    vy = x(9)*sin(x(5))-x(4)-x(11);
    yaw = x(6)+x(12);
    [lo,hi] = bounds([vx;vy;x(6:8)]);
    lateral = max(abs([lo(2),hi(2)]));
    limit = cfg.model;
    assert(lo(1)>max(limit.speedMinimum,limit.kinematicSpeedRange(2)) && hi(1)<=limit.speedMaximum ...
        && lateral<=min(limit.lateralVelocityMaximum,lo(1)*tan(limit.sideslipMaximum)) ...
        && width(6)<=limit.yawRateMaximum && width(7)<=cfg.outputFeedback.steeringMaximum ...
        && lo(5)>=cfg.actuation.brakingRatioMinimum && hi(5)<=cfg.actuation.brakingRatioMaximum, ...
        'pcbf:domain','The complete segment box must be inside the dynamic bicycle domain.');
    [body,acc] = nrmmJointEnclosure([0;0;0;vx;vy;x(6)],x(7:8),x(13:16),cfg);
    model.accelerationMps2 = norm(abs(acc.center)+radius(acc));
    model.rangeM = norm(abs(trim(1:2))+width(1:2))+error(1);
    assert(model.accelerationMps2+o.accelerationError<=o.imuAccelerationMax ...
        && model.rangeM<o.rangeMax && norm(width(3:4))+error(2)<o.relativeSpeedMax, ...
        'pcbf:sensing','The physical domain exceeds the observer contract.');
    field = [x(3)+yaw*x(2);x(4)-yaw*x(1); ...
        -acc(1)+yaw*x(4);-acc(2)-yaw*x(3);-x(6);body(6)];
    % Retain all affine state columns. Include any center shift from
    % nonlinear arithmetic in the remainder so the nominal trim stays exact.
    model.a = [field.generator(:,1:8)./width';zeros(2,8)];
    model.b = [zeros(6,2);eye(2)];
    model.d = [kron(r.gain(1:2),eye(2));zeros(4,2)]/sqrt(r.chi);
    other = abs(field.center)+sum(abs(field.generator(:,9:end)),2)+field.remainder;
    other(3:4) = other(3:4)+o.flow.lc+error(3)+o.accelerationError;
    other(5) = other(5)+o.curvatureMax*c.speedMps(2);
    model.w = [other;0;0];
    innovation = sqrt(r.chi)*(r.epsilon+error(1));
    model.derivative = abs(model.a)*width+model.w+vecnorm(model.d,2,2)*innovation;
end

function gram = weightedGram(shifted,source,h)
    % Integral of exp((F+alpha*I/2)*v)*source*exp((F+alpha*I/2)'*v).
    flow = expm(h*[shifted source;zeros(8) -shifted']);
    gram = flow(1:8,9:16)*flow(1:8,1:8)';
    gram = (gram+gram')/2;
end

function k = feedbackGain(model,alpha,scale)
    % In normalized state coordinates make F+alpha*I/2 Hurwitz.
    a = scale\model.a*scale+alpha/2*eye(8);
    b = scale\model.b;
    x = sdpvar(8,8,'symmetric');
    y = sdpvar(2,8,'full');
    slack = sdpvar(1);
    f = a*x+b*y;
    constraints = [trace(x)==8,x>=slack*eye(8),f+f'<=-slack*eye(8)];
    status = optimize(constraints,-slack,sdpsettings('solver','sedumi','verbose',0));
    assert(status.problem==0 && value(slack)>0,'pcbf:gain','No certified continuous gain.');
    k = (value(y)/value(x))/scale;
end

function shape = invariantShape(shifted,forcing,scale)
    % Continuous Lyapunov equation for the recovered gain. Check the
    % differential inequality in physical coordinates before prediction.
    f = scale\shifted*scale;
    assert(max(real(eig(f)))<0,'pcbf:gain','The shifted feedback matrix must be Hurwitz.');
    rhs = scale\forcing/scale+1e-10*eye(8);
    op = kron(eye(8),f)+kron(f,eye(8));
    x = reshape(-(op\rhs(:)),8,8);
    shape = scale*((x+x')/2)*scale;
    gap = -shifted*shape-shape*shifted'-forcing;
    assert(all(isfinite(shape),'all') && min(eig((gap+gap')/2))>0, ...
        'pcbf:storage','The differential storage inequality failed.');
end

function rows = regionRows(d,m,width,count)
    % Reserve motion up to first contact on each subinterval. The
    % actuator tube follows the nominal line between z(0) and z(T).
    index = 1:6;
    rows.map = zeros(6*count+4,10);
    rows.room = zeros(6*count+4,1);
    duration = d.h/count;
    room = width-sqrt(diag(d.shape))-1e-9*width;
    for j = 1:count
        flow = expm((j-1)*duration*d.generator);
        selector = 6*(j-1)+index;
        rows.map(selector,:) = flow(index,:);
        rows.room(selector) = room(index)-duration*m.derivative(index);
    end
    actuators = 7:8;
    start = eye(8,10);
    finish = [d.phi,d.input];
    rows.map(end-3:end,:) = [start(actuators,:);finish(actuators,:)];
    rows.room(end-3:end) = repmat(room(actuators),2,1);
    assert(all(rows.room>0),'pcbf:region', ...
        'The joint enclosure and continuous drift reserve must fit the local region.');
end

function g = geometryBounds(c,cfg,d,m)
    o = c.observer;
    theta = d.h*c.halfWidth(6);
    n = complex(d.normal(1),d.normal(2));
    % Course in the entrance axes differs by at most the accumulated yaw.
    halfAngleRad = c.halfWidth(5)+[0,theta];
    slip = asin(o.curvatureMax*o.rearDistance)*[-1,1];
    data = struct('targetLengthM',cfg.target.defaultLength, ...
        'targetWidthM',cfg.target.defaultWidth,'h',d.h,'plant',cfg,'speedBoundMps',c.speedMps(2));
    g = pcbfTargetHold(data,n,[-halfAngleRad;halfAngleRad],slip,m.accelerationMps2,o.flow.lc);
    g.egoSupportM = pcbfFootprintSupport(n,cfg.vehicle.length/2,cfg.vehicle.width/2,0,theta);
    g.target = data;
    g.accelerationMps2 = m.accelerationMps2;
end
