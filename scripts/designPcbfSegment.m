function d = designPcbfSegment(c,cfg)
%designPcbfSegment Certify a common relative-coordinate transition.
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
    d.desiredM = cfg.outputFeedback.clearanceMeters+cfg.outputFeedback.clearanceReserveMeters;
    d.floorM = cfg.outputFeedback.clearanceMeters;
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
    [d.phi,d.input,gram] = flowMaps(model,h,r.alpha);
    % Normalize innovation by sqrt(chi). The normalized source is at most alpha.
    % Its total supply on a segment is 1-exp(-alpha*h).
    source = -expm1(-r.alpha*h);
    d.gamma = 0.25/c.levelCap;
    d.lambda = 1-source/2;
    supply = 0.99*(1-d.lambda-d.gamma*source);
    d.returnRoom = 1-sqrt(d.lambda+d.gamma*source+supply);
    % Inscribe a box in the spare joint norm. Passing a center inside
    % this box preserves the exit certificate and all shifted rows.
    d.centerRoom = d.returnRoom/sqrt(8);
    assert(supply>0 && d.lambda<1,'pcbf:budget','Insufficient joint storage budget.');
    scale = diag(c.halfWidth);
    if isfield(c,'gain')
        validateattributes(c.gain,{'double'},{'real','finite','size',[2 8]});
        d.gain = c.gain;
    else
        d.gain = feedbackGain(d.phi,d.input,d.lambda,scale);
    end
    closed = d.phi+d.input*d.gain;
    noise = d.gain(:,5:6)*diag(d.readout);
    % Bound the integral of the residual box using a positive comparison flow.
    % The same two entrance errors affect the entire arc through input*noise.
    box = diag(integralBox(model,h));
    factors = [box,d.input*noise];
    active = any(factors~=0,1);
    residual = nnz(active)*(factors*factors');
    forcing = gram/d.gamma+residual/supply;
    d.shape = invariantShape(closed,d.lambda,forcing,scale);
    d.factor = chol(d.shape,'lower')\eye(8);
    d.rateMargin = sqrt(sum((d.gain*d.shape).*d.gain,2))+sum(abs(noise),2);
    assert(all(d.rateLimit>=d.rateMargin),'pcbf:rate','The tube exceeds the rate limits.');
    d.hard = regionRows(d,model,c.halfWidth,cfg.outputFeedback.validationSubsteps,r.alpha);
    d.geometry = geometryBounds(c,cfg,d,model);
    n = [d.normal;zeros(6,1)];
    d.projectionM = sqrt(n'*d.shape*n+r.p(1,1)/d.gamma);
    d.shiftM = d.returnRoom*sqrt(n'*d.shape*n);
    % Keep the three directional factors separate on the observed segment.
    d.first = struct('propagatedM',sqrt(n'*closed*d.shape*closed'*n), ...
        'residualM',norm(n'*factors,1),'innovationM',sqrt(n'*gram*n+r.p(1,1)), ...
        'source',source);
    d.rotationM = min(2,h*c.halfWidth(6))*model.rangeM;
    % Both endpoints of a self-returning segment translate by the same amount.
    g = d.geometry;
    d.diagonalM = d.desiredM-pcbfHoldClearance(0,-d.rotationM,g.supportM, ...
        g.diskCurvatureM,g.savingM,g.extraCurvatureM);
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

function [phi,input,gram] = flowMaps(m,t,alpha)
    % Exact linear maps and discounted innovation Gramian by block exponentials.
    flow = expm(t*[m.a,m.b;zeros(2,10)]);
    phi = flow(1:8,1:8);
    phi(:,1:2) = eye(8,2);
    input = flow(1:8,9:10);
    f = m.a+alpha*eye(8)/2;
    pair = expm(t*[f,m.d*m.d';zeros(8),-f']);
    gram = pair(1:8,9:16)*pair(1:8,1:8)';
    gram = (gram+gram')/2;
end

function box = integralBox(m,t)
    comparison = abs(m.a)-diag(abs(diag(m.a)))+diag(diag(m.a));
    flow = expm(t*[comparison,m.w;zeros(1,9)]);
    box = flow(1:8,end);
end

function k = feedbackGain(phi,input,lambda,scale)
    % A contraction LMI in normalized coordinates, with fixed physical gain
    % recovery before enclosing its observation error.
    a = scale\phi*scale;
    b = scale\input;
    x = sdpvar(8,8,'symmetric');
    y = sdpvar(2,8,'full');
    slack = sdpvar(1);
    f = a*x+b*y;
    constraints = [trace(x)==8, x>=slack*eye(8), ...
        [lambda*x,f;f',x]>=slack*eye(16)];
    status = optimize(constraints,-slack,sdpsettings('solver','sedumi','verbose',0));
    assert(status.problem==0 && value(slack)>0,'pcbf:gain','No contracting segment gain.');
    k = (value(y)/value(x))/scale;
end

function shape = invariantShape(closed,lambda,forcing,scale)
    f = (scale\closed*scale)/sqrt(lambda);
    assert(max(abs(eig(f)))<1,'pcbf:gain','The recovered gain fails the spectral condition.');
    rhs = scale\forcing/scale+1e-10*eye(8);
    x = reshape((eye(64)-kron(f,f))\rhs(:),8,8);
    shape = scale*((x+x')/2)*scale;
    gap = shape-closed*shape*closed'/lambda-forcing;
    assert(all(isfinite(shape),'all') && min(eig((gap+gap')/2))>0, ...
        'pcbf:storage','The recovered shape fails the joint storage inequality.');
end

function rows = regionRows(d,m,width,count,alpha)
    % Bound the flow at the left of every subinterval, then reserve the
    % full possible drift to first contact. Actuators interpolate linearly.
    index = 1:6;
    rows.map = zeros(6*count,10);
    rows.room = zeros(6*count,1);
    duration = d.h/count;
    for j = 1:count
        t = (j-1)*duration;
        [phi,input,gram] = flowMaps(m,t,alpha);
        f = phi+input*d.gain;
        budget = 1-d.gamma*expm1(-alpha*t);
        tube = sqrt(max(0,budget*diag(f*d.shape*f'+gram/d.gamma)));
        selector = 6*(j-1)+index;
        image = integralBox(m,t)+abs(input*d.gain(:,5:6))*d.readout;
        room = width-tube-image-duration*m.derivative;
        rows.map(selector,:) = [phi(index,:),input(index,:)];
        rows.room(selector) = room(index)-1e-9*width(index);
    end
    rows.actuatorRoom = width(7:8)-sqrt(diag(d.shape(7:8,7:8)))-1e-9*width(7:8);
    assert(all([rows.room;rows.actuatorRoom]>0),'pcbf:region', ...
        'The joint enclosure and continuous drift reserve must fit the local region.');
end

function g = geometryBounds(c,cfg,d,m)
    o = c.observer;
    v = mean(c.speedMps);
    theta = d.h*c.halfWidth(6);
    n = complex(d.normal(1),d.normal(2));
    % Course in the entrance axes differs by at most the accumulated yaw.
    course = c.halfWidth(5)+[0,theta];
    radius = diff(c.speedMps)/2+2*v*sin(min(pi,course)/2);
    slip = asin(o.curvatureMax*o.rearDistance)*[-1,1];
    data = struct('targetLengthM',cfg.target.defaultLength, ...
        'targetWidthM',cfg.target.defaultWidth,'h',d.h,'plant',cfg);
    g = pcbfTargetHold(data,n,[v,v],radius,slip,m.accelerationMps2,o.flow.lc);
    g.supportM = pcbfDiskSupport(n,cfg.vehicle,0,theta,data.targetLengthM,data.targetWidthM);
    g.target = data;
    g.accelerationMps2 = m.accelerationMps2;
end
