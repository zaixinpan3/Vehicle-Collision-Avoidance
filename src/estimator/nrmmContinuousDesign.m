function cfg = nrmmContinuousDesign(cfg, rates, samples)
%NRMMCONTINUOUSDESIGN Prepare fixed continuous injection gains before admission.
% Optional samples are vertically stacked cells from
% predictiveSafetyGeometry.radarRows(plan,tau). Each cell holds a matrix
% of scaled radar rows for one clearance test. Empty selects the reference.
% Solve the common-vertex radar minimax SDP at each requested decay rate. The ego
% filter uses a verified Riccati candidate while closing its IMU limits.
    arguments
        cfg (1,1) struct
        rates (1,:) double {mustBePositive,mustBeFinite,mustBeReal,mustBeNonempty} = [1 2 4 8]
        samples (:,1) cell = cell(0,1)
    end
    for j = 1:numel(samples)
        validateattributes(samples{j},{'double'},{'real','finite','ncols',6,'nonempty'});
    end
    assert(~any(isfield(cfg,{'flow','gnss','radar','designInputs'})), ...
        'nrmmFlow:design','Start from an unprepared nrmmEllipsoidConfig.');
    for key = ["sampleTime","positionError","radarError","rearDistance","lambda"]
        validateattributes(cfg.(key),{'double'},{'scalar','finite','real','positive'});
    end
    for key = ["rangeMax","relativeSpeedMax","imuAccelerationMax","accelerationError", ...
            "yawRateError","targetSpeedMax","targetAccelerationMax","curvatureMax","eta"]
        validateattributes(cfg.(key),{'double'},{'scalar','finite','real','nonnegative'});
    end
    validateattributes(cfg.allowStop,{'logical'},{'scalar'});
    h = cfg.sampleTime;
    assert(cfg.lambda>=h && cfg.eta<1 && cfg.curvatureMax*cfg.rearDistance<1, ...
        'nrmmFlow:design','Invalid lookahead, contraction or target domain.');
    % Interpolate fixes on each completed IMU interval. The chord error
    % is at most acceleration*h^2/8. A measured rotation to each endpoint
    % adds at most er*range*2*t*(h-t)/h to the relative chord error.
    er = cfg.yawRateError;
    ea = cfg.accelerationError;
    v = cfg.targetSpeedMax;
    a = cfg.targetAccelerationMax;
    turn = v*cfg.curvatureMax;
    lc = hypot(a,turn*v);
    jerk = turn*hypot(3*a,turn*v);
    accel = cfg.imuAccelerationMax+ea;
    ep = cfg.positionError+accel*h^2/8;
    ey = cfg.radarError+(accel+lc)*h^2/8+er*cfg.rangeMax*h/2;
    l = cfg.lambda;
    rows = [1 0 0;1 l 0;1 l+h/(1-cfg.eta) (l*h+h^2/2)/(1-cfg.eta)];
    b = [er*cfg.rangeMax;ea+er*cfg.relativeSpeedMax;jerk+er*lc];
    radar = bestMetric(b,ey,rates,rows,turn,samples);
    radar.sampleCount = numel(samples);
    radar.omegaMax = turn;
    radar.reference = rows(3,:);
    radar.duration = h;
    % The reference is common to every action. Compute its norm for
    % the actual generator of the completed window at the readout.
    % U starts at zero. A quadratic Lyapunov estimate for F holds under
    % every common gyro rotation. Recheck the limits after gain recovery.
    limits = [0;0];
    for attempt = 1:20
        ego = bestMetric([er*limits(1);ea+er*limits(2)],ep,rates,[1 0;1 l],0,cell(0,1));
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
    % With kF = alpha*[1-dF^2]+, kF*dF^2 <= alpha/4.
    jMax = (ego.chi*limits(1)^2+ego.alpha)/(2*ego.alpha);
    ego.noiseConstant = 1+1/4+er^2*jMax/ego.alpha^2;
    cfg.innovationFloor = 0;
    cfg.nonlinear = false; % Disable the separate sampled predictor.
    cfg.designInputs = cfg;
    cfg.flow = struct('ego',ego,'radar',radar,'imuLimits',limits,'lc',lc,'jerk',jerk);
end

function best = bestMetric(limits,epsilon,rates,rows,turn,samples)
    persistent radarKey radarMetric
    n = numel(limits);
    key = {limits,epsilon,rates,rows,turn,samples};
    if n==3 && isequal(key,radarKey)
        best = radarMetric;
        return
    end
    chain = diag(ones(n-1,1),1);
    h = eye(1,n);
    active = limits>0;
    g = diag(limits);
    g = g(:,active);
    vertices = unique(turn*[1+3i,1-3i,-1+3i,-1-3i]);
    bestCost = Inf;
    for alpha = rates
        beta = zeros(n,1);
        if n==3
            [w,weights] = clearanceMetric(chain,g,epsilon,alpha,rows,vertices,samples);
            if isempty(w),continue;end
            beta(active) = weights;
        else
            rate = alpha/(1+nnz(active));
            beta(active) = rate;
            a = chain+0.51*alpha*eye(n);
            [vectors,values] = eig([a' -rate/epsilon^2*(h'*h);-g*g'/rate -a],'vector');
            basis = vectors(:,real(values)<0);
            if size(basis,2)~=n || rcond(basis(1:n,:))<eps,continue;end
            w = real(basis(1:n,:)/basis(n+1:end,:));
        end
        w = (w+w')/2;
        gamma = alpha-sum(beta);
        chi = gamma/epsilon^2;
        if gamma<=0 || any(beta(active)<=0) || min(eig(w))<=0,continue;end
        % Recheck every physical vertex after undoing the congruence.
        margin = Inf;
        for generator = vertices
            drift = chain;
            drift(n,n) = generator;
            top = drift'*w+w*drift+alpha*w-chi*h'*h;
            lmi = [top w*g;g'*w -diag(beta(active))];
            margin = min(margin,-max(eig(lmi)));
        end
        if ~(margin>0),continue;end
        p = w\eye(n);
        p = (p+p')/2;
        cost = max(diag(rows*p*rows'));
        if ~isempty(samples)
            shape = kron(p,eye(2));
            supports = cellfun(@(r) sum(sqrt(max(0,sum((r*shape).*r,2)))),samples);
            cost = max(supports)^2;
        end
        if cost<bestCost
            bestCost = cost;
            gain = chi*p(:,1);
            best = struct('w',w,'p',p,'gain',gain,'f',chain-gain*h, ...
                'alpha',alpha,'chi',chi,'beta',beta,'gamma',gamma, ...
                'limits',limits,'epsilon',epsilon,'rowRadius',sqrt(cost),'rows',rows,'vertexMargin',margin);
        end
    end
    assert(isfinite(bestCost),'nrmmFlow:design','No verified continuous LMI candidate.');
    if n==3
        radarKey = key;
        radarMetric = best;
    end
end

function [w,weights] = clearanceMetric(chain,g,epsilon,alpha,rows,vertices,samples)
    root = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'solver');
    if isempty(which('sdpvar')),addpath(genpath(fullfile(root,'YALMIP')));end
    if isempty(which('sedumi')),addpath(genpath(fullfile(root,'sedumi')));end
    % Congruence preconditioning. The same scalar normalizes all three
    % supports, so the objective still compares errors in meters.
    rate = max([alpha 1 (norm(g)/epsilon)^(1/3)]);
    scale = diag(epsilon*rate.^(0:2));
    a = scale\chain*scale;
    g = scale\g;
    rows = rows*scale;
    rows = rows/max(vecnorm(rows,2,2));
    metric = sdpvar(3,3,'symmetric');
    t = sdpvar(1);
    n = size(g,2);
    weights = zeros(0,1);
    gamma = alpha;
    if n>0
        weights = sdpvar(n,1);
        gamma = alpha-sum(weights);
    end
    slack = 1e-7*min(1,alpha);
    constraints = [metric>=slack*eye(3)];
    % Conjugate vertices give equivalent constraints for real W.
    for generator = vertices(imag(vertices)>=0)
        drift = a;
        drift(3,3) = real(generator);
        lmi = drift'*metric+metric*drift+alpha*metric-gamma*diag([1 0 0]);
        if n>0
            lmi = [lmi metric*g;g'*metric -diag(weights)];
        end
        % Real representation of the Hermitian inequality for SeDuMi.
        if imag(generator)~=0
            e = diag([0 0 imag(generator)]);
            skew = [metric*e-e*metric zeros(3,n);zeros(n,3+n)];
            lmi = [lmi -skew;skew lmi];
        end
        constraints = [constraints,lmi<=-slack*eye(size(lmi,1))]; %#ok<AGROW>
    end
    if n>0,constraints = [constraints,gamma>=slack];end
    if isempty(samples)
        for j = 1:3
            row = rows(j,:);
            constraints = [constraints,[t row;row' metric]>=0]; %#ok<AGROW>
        end
    else
        % Normalize each nonzero block before lifting. Undo its individual
        % normalization in the sum. One common denominator scales t.
        raw = vertcat(samples{:})*kron(scale,eye(2));
        magnitude = vecnorm(raw,2,2);
        active = magnitude>0;
        assert(any(active),'nrmmFlow:design','All clearance responses vanish.');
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
    end
    result = optimize(constraints,t,sdpsettings('solver','sedumi','verbose',0));
    w = [];
    if ~ismember(result.problem,[0 4]),return;end
    w = scale\value(metric)/scale;
    if n>0,weights = value(weights);end
    if any(~isfinite([w(:);weights])),w = [];end
end
