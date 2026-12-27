function cfg = nrmmContinuousDesign(cfg, rates, samples)
%NRMMCONTINUOUSDESIGN Prepare fixed continuous injection gains before admission.
% Optional samples are vertically stacked cells from
% predictiveSafetyGeometry.radarRows(plan,tau). Each cell holds the scaled
% initial radar projection for one control node. The initial design uses 0, h and 2h.
% Use the same chain LMI for the three radar states and the two
% translational ego states. The physical jerk bound enters the supply.
    arguments
        cfg (1,1) struct
        rates (1,:) double {mustBePositive,mustBeFinite,mustBeReal,mustBeNonempty} = [1 2 4 8]
        samples (:,1) cell = cell(0,1)
    end
    for j = 1:numel(samples)
        validateattributes(samples{j},{'double'},{'real','finite','ncols',6,'nonempty'});
    end
    assert(isempty(setdiff(fieldnames(cfg),fieldnames(nrmmEllipsoidConfig()))), ...
        'nrmmFlow:design','Start from an unprepared nrmmEllipsoidConfig.');
    for key = ["sampleTime","positionError","radarError","rearDistance","lambda"]
        validateattributes(cfg.(key),{'double'},{'scalar','finite','real','positive'});
    end
    for key = ["rangeMax","relativeSpeedMax","imuAccelerationMax","accelerationError", ...
            "yawRateError","targetSpeedMax","targetAccelerationMax","curvatureMax", ...
            "tangentialJerkMaxMps3"]
        validateattributes(cfg.(key),{'double'},{'scalar','finite','real','nonnegative'});
    end
    h = cfg.sampleTime;
    assert(cfg.lambda>=h && cfg.curvatureMax*cfg.rearDistance<1, ...
        'nrmmFlow:design','Invalid lookahead or target domain.');
    % Interpolate fixes on each completed IMU interval. The chord error
    % is at most acceleration*h^2/8. A measured rotation to each endpoint
    % adds at most er*range*2*t*(h-t)/h to the relative chord error.
    er = cfg.yawRateError;
    ea = cfg.accelerationError;
    v = cfg.targetSpeedMax;
    a = cfg.targetAccelerationMax;
    turn = v*cfg.curvatureMax;
    lc = hypot(a,turn*v);
    % Constant sideslip gives inertial jerk components dA/dt-V*turn^2
    % and 3*A*turn in the course frame. Bound both in m/s^3.
    jerk = hypot(cfg.tangentialJerkMaxMps3+v*turn^2,3*a*turn);
    accel = cfg.imuAccelerationMax+ea;
    ep = cfg.positionError+accel*h^2/8;
    ey = cfg.radarError+(accel+lc)*h^2/8+er*cfg.rangeMax*h/2;
    l = cfg.lambda;
    % Reference position rows at three control nodes under zero drift.
    t = (0:2)'*h;
    rows = [ones(3,1) t t.^2/2];
    b = [er*cfg.rangeMax;ea+er*cfg.relativeSpeedMax;jerk+er*lc];
    radar = bestMetric(b,ey,rates,rows,samples);
    % The metric and dissipation matrix both carry the factor chi.
    [radar.reserveRatePerS,radar.processMetric] = ...
        nrmmContinuousObserver.reserveRate(radar.w,radar.alpha,radar.chi);
    radar.reference = rows(2,:);
    radar.duration = h;
    % A quadratic Lyapunov estimate for the IMU filter F holds under
    % every common gyro rotation. Recheck the limits after gain recovery.
    limits = [0;0];
    for attempt = 1:20
        ego = bestMetric([er*limits(1);ea+er*limits(2)],ep,rates,[1 0;1 l],cell(0,1));
        f = ego.f;
        op = kron(eye(2),f')+kron(f',eye(2));
        y = reshape(-op\reshape(eye(2),4,1),2,2);
        y = (y+y')/2;
        chol(y);
        required = 2*max(eig(y))*sqrt(y(2,2)*diag(y\eye(2)))*cfg.imuAccelerationMax;
        if all(required<=limits),break;end
        limits = max(limits,1.1*required);
    end
    assert(all(required<=limits),'nrmmFlow:design','Unable to verify IMU channel bounds.');
    % For U(0) = [0;moment], the same invariant Y-ellipsoid fits the
    % component limits if |moment| is below this threshold in m/s.
    ego.initialMomentLimit = min(limits./sqrt(y(2,2)*diag(y\eye(2))));
    % With kF = alpha*[1-dF^2]+, kF*dF^2 <= alpha/4.
    jMax = (ego.chi*limits(1)^2+ego.alpha)/(2*ego.alpha);
    ego.noiseConstant = 1+1/4+er^2*jMax/ego.alpha^2;
    cfg.designInputs = cfg;
    cfg.flow = struct('ego',ego,'radar',radar,'imuLimits',limits,'lc',lc,'jerk',jerk);
end

function best = bestMetric(limits,epsilon,rates,rows,samples)
    n = numel(limits);
    if isempty(samples)
        samples = num2cell(kron(rows,[1 0]),2);
    end
    chain = diag(ones(n-1,1),1);
    h = eye(1,n);
    active = limits>0;
    g = diag(limits);
    g = g(:,active);
    bestCost = Inf;
    for alpha = rates
        [w,weights] = projectionMetric(chain,g,epsilon,alpha,samples);
        if isempty(w),continue;end
        beta = zeros(n,1);
        beta(active) = weights;
        w = (w+w')/2;
        gamma = alpha-sum(beta);
        chi = gamma/epsilon^2;
        if gamma<=0 || any(beta(active)<=0) || min(eig(w))<=0,continue;end
        % Recheck the differential LMI in physical units.
        top = chain'*w+w*chain+alpha*w-chi*(h'*h);
        lmi = [top w*g;g'*w -diag(weights)];
        margin = -max(eig((lmi+lmi')/2));
        if ~(margin>0),continue;end
        p = w\eye(n);
        p = (p+p')/2;
        shape = kron(p,eye(2));
        supports = cellfun(@(r) sum(sqrt(max(0,sum((r*shape).*r,2)))),samples);
        cost = max(supports)^2;
        if cost<bestCost
            bestCost = cost;
            gain = chi*p(:,1);
            best = struct('w',w,'p',p,'gain',gain,'f',chain-gain*h, ...
                'alpha',alpha,'chi',chi,'beta',beta,'gamma',gamma, ...
                'limits',limits,'epsilon',epsilon,'rowRadius',sqrt(cost),'rows',rows,'lmiMargin',margin, ...
                'sampleCount',numel(samples));
        end
    end
    assert(isfinite(bestCost),'nrmmFlow:design','No verified continuous LMI candidate.');
end

function [w,weights] = projectionMetric(chain,g,epsilon,alpha,samples)
    root = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'solver');
    if isempty(which('sdpvar')),addpath(genpath(fullfile(root,'YALMIP')));end
    if isempty(which('sedumi')),addpath(genpath(fullfile(root,'sedumi')));end
    order = size(chain,1);
    rate = max([alpha 1 (norm(g)/epsilon)^(1/order)]);
    scale = diag(epsilon*rate.^(0:order-1));
    a = scale\chain*scale;
    g = scale\g;
    metric = sdpvar(order,order,'symmetric');
    t = sdpvar(1);
    n = size(g,2);
    weights = zeros(0,1);
    gamma = alpha;
    if n>0
        weights = sdpvar(n,1);
        gamma = alpha-sum(weights);
    end
    slack = 1e-7*min(1,alpha);
    output = eye(1,order);
    lmi = a'*metric+metric*a+alpha*metric-gamma*(output'*output);
    if n>0
        lmi = [lmi metric*g;g'*metric -diag(weights)];
    end
    constraints = [metric>=slack*eye(order),lmi<=-slack*eye(order+n)];
    if n>0,constraints = [constraints,gamma>=slack];end
    % Normalize each nonzero block before lifting. Undo its individual
    % normalization in the sum. One common denominator scales t.
    raw = vertcat(samples{:})*kron(scale,eye(2));
    magnitude = vecnorm(raw,2,2);
    active = magnitude>0;
    assert(any(active),'nrmmFlow:design','All projection rows vanish.');
    index = repelem((1:numel(samples)).',cellfun(@(r) size(r,1),samples));
    normed = raw(active,:)./magnitude(active);
    count = nnz(active);
    u = sdpvar(count,1);
    r = sdpvar(count,1);
    realMetric = kron(metric,eye(2));
    for j = 1:count
        row = u(j)*normed(j,:);
        constraints = [constraints,[realMetric row';row 1]>=0, ...
            [r(j) 1;1 u(j)]>=0]; %#ok<AGROW>
    end
    sums = sparse(index(active),1:count,magnitude(active)/max(magnitude),numel(samples),count);
    constraints = [constraints,sums*r<=t];
    result = optimize(constraints,t,sdpsettings('solver','sedumi','verbose',0));
    w = [];
    if ~ismember(result.problem,[0 4]),return;end
    w = scale\value(metric)/scale;
    if n>0,weights = value(weights);end
    if any(~isfinite([w(:);weights])),w = [];end
end
