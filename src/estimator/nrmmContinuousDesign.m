function cfg = nrmmContinuousDesign(cfg, rates)
%NRMMCONTINUOUSDESIGN Prepare fixed continuous injection gains before admission.
% rates lists candidate decay rates in inverse seconds. Each candidate uses
% fixed positive rate fractions and a stabilizing Riccati solution with
% strict slack. Check the actual LMI and minimize the worst row support
% over this finite family. No optimization is performed at a reading.
    arguments
        cfg (1,1) struct
        rates (1,:) double {mustBePositive,mustBeFinite,mustBeReal,mustBeNonempty} = [1 2 4 8]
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
    radar = bestMetric(b,ey,rates,rows,turn);
    % U starts at zero. A quadratic Lyapunov estimate for F holds under
    % every common gyro rotation. Recheck the limits after gain recovery.
    limits = [0;0];
    for attempt = 1:20
        ego = bestMetric([er*limits(1);ea+er*limits(2)],ep,rates,[1 0;1 l],0);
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
    cfg.innovationFloor = 0;
    cfg.nonlinear = false; % Disable the separate sampled predictor.
    cfg.designInputs = cfg;
    cfg.flow = struct('ego',ego,'radar',radar,'imuLimits',limits,'lc',lc,'jerk',jerk);
end

function best = bestMetric(limits,epsilon,rates,rows,turn)
    n = numel(limits);
    chain = diag(ones(n-1,1),1);
    h = eye(1,n);
    active = limits>0;
    g = diag(limits);
    g = g(:,active);
    bestCost = Inf;
    for alpha = rates
        gamma = alpha/(1+nnz(active));
        beta = gamma*double(active);
        chi = gamma/epsilon^2;
        % Young majorant of d*E*P + conj(d)*P*E, E = e_n*e_n'.
        % Candidate generation only. Check the actual Hermitian LMIs below.
        proj = zeros(n);
        weights = 1;
        if turn>0
            proj(n,n) = 1;
            weights = logspace(-4,6,41)*max(1,limits(end)^2/gamma);
        end
        vertices = turn*[1+3i,1-3i,-1+3i,-1-3i];
        for delta = weights
            a = chain+0.51*alpha*eye(n);
            c = chi*(h'*h)-(10*turn^2/delta)*proj;
            q = g*g'/gamma+delta*proj;
            [vectors,values] = eig([a' -c;-q -a],'vector');
            basis = vectors(:,real(values)<0);
            if size(basis,2)~=n || rcond(basis(1:n,:))<eps,continue;end
            p = real(basis(n+1:end,:)/basis(1:n,:));
            p = (p+p')/2;
            if min(eig(p))<=0,continue;end
            w = p\eye(n);
            w = (w+w')/2;
            cost = max(diag(rows*p*rows'));
            if cost>=bestCost,continue;end
            margin = Inf;
            for d = vertices
                f = chain+d*proj;
                top = f'*w+w*f+alpha*w-chi*h'*h;
                lmi = [top w*g;g'*w -diag(beta(active))];
                margin = min(margin,-max(eig(lmi)));
            end
            if margin>0
                bestCost = cost;
                gain = chi*p(:,1);
                best = struct('w',w,'p',p,'gain',gain,'f',chain-gain*h, ...
                    'alpha',alpha,'chi',chi,'beta',beta,'gamma',gamma, ...
                    'limits',limits,'epsilon',epsilon,'rowRadius',sqrt(cost), ...
                    'omegaMax',turn,'vertexMargin',margin);
            end
        end
    end
    assert(isfinite(bestCost),'nrmmFlow:design','No verified continuous LMI candidate.');
end
