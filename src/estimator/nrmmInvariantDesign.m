function cfg = nrmmInvariantDesign(cfg,rx,rz,alphaGrid)
%NRMMINVARIANTDESIGN Offline directional observer design (SI units).
% rx covers relative position, speed difference and target acceleration.
% rz covers world position, world velocity and heading phasor. For example,
% c = nrmmEllipsoidConfig(0.05);
% c = nrmmInvariantDesign(c,[c.radarError;1;2],[c.positionError;1;.1],[.4 .5 .6]);
% Optional radarInitialAlpha changes the first transition only, retaining
% the relative allocation among the process and measurement weights.
% Each alpha solves a small strictly feasible log-det barrier SDP. Retain
% feasible iterates only. No solver or matrix optimization runs at a fix.
    arguments
        cfg (1,1) struct
        rx (3,1) double {mustBeReal,mustBeFinite,mustBePositive}
        rz (3,1) double {mustBeReal,mustBeFinite,mustBePositive}
        alphaGrid (1,:) double {mustBeReal,mustBeFinite,mustBeNonempty} = 0.5
    end
    for name = ["sampleTime","positionError","radarError","innovationFloor"]
        validateattributes(cfg.(name),{'double'},{'real','scalar','finite','positive'});
    end
    for name = ["rangeMax","relativeSpeedMax","imuAccelerationMax","headingChordMax", ...
            "accelerationError","yawRateError","targetSpeedMax","targetAccelerationMax","curvatureMax"]
        validateattributes(cfg.(name),{'double'},{'real','scalar','finite','nonnegative'});
    end
    validateattributes(cfg.allowStop,{'logical'},{'scalar'});
    validateattributes(cfg.nonlinear,{'logical'},{'scalar'});
    h = cfg.sampleTime;
    validateattributes(cfg.lambda,{'double'},{'scalar','real','finite','>=',h});
    validateattributes(cfg.eta,{'double'},{'scalar','real','>=',0,'<',1});
    validateattributes(cfg.transitionSteps,{'double'},{'scalar','integer','nonnegative','finite'});
    assert(all(alphaGrid>0 & alphaGrid<1) && cfg.innovationFloor<=1 && cfg.headingChordMax<=2, ...
        'nrmmEllipsoid:design','Invalid contraction, heading chord or floor.');
    if ~isfield(cfg,'radarInitialAlpha')
        cfg.radarInitialAlpha = [];
    end
    if ~isempty(cfg.radarInitialAlpha)
        validateattributes(cfg.radarInitialAlpha,{'double'},{'scalar','real','>',0,'<',1});
        assert(cfg.transitionSteps>0,'nrmmEllipsoid:design','Initial alpha needs a transition.');
    end
    omega = cfg.curvatureMax*cfg.targetSpeedMax;
    a = cfg.targetAccelerationMax;
    lc = hypot(a,omega*cfg.targetSpeedMax);
    jerk = omega*hypot(3*a,omega*cfg.targetSpeedMax);
    er = cfg.yawRateError;
    b = [er*cfg.rangeMax cfg.accelerationError+er*cfg.relativeSpeedMax jerk+er*lc];
    % Dimensionless coordinates diag(1,h,h^2)/epsilon. A column of
    % T(t) has monomial entries t^p/p!, so moments use 1/(p+q+1).
    radar = channels(h,b,cfg.radarError);
    if cfg.allowStop && a>0
        radar{end+1} = sqrt(3)*a*h^2/cfg.radarError*diag([.5 1 1]);
    end
    egoBound = cfg.accelerationError+cfg.imuAccelerationMax*cfg.headingChordMax;
    gnss = channels(h,[0 egoBound],cfg.positionError);
    lambda = cfg.lambda;
    rows = [1 0 0;1 lambda 0;1 lambda+h/(1-cfg.eta) (lambda*h+h^2/2)/(1-cfg.eta)];
    cfg.radar = schedule(h,rx,cfg.radarError,radar,rows,cfg.transitionSteps,alphaGrid,cfg.radarInitialAlpha);
    cfg.gnss = schedule(h,rz(1:2),cfg.positionError,gnss,[1 0;1 lambda],cfg.transitionSteps,alphaGrid,[]);
    cfg.radar.jerkBound = jerk;
    % Physical order is retained even when a zero channel has no factor.
    cfg.radar.channelBounds = [b a*cfg.allowStop];
    cfg.gnss.channelBounds = egoBound;
    cfg.designInputs = rmfield(cfg,intersect(fieldnames(cfg),{'radar','gnss','designInputs','rearDistance'}));
end

function factors = channels(h,b,epsilon)
    n = numel(b);
    factors = {};
    for j = find(b>0)
        powers = (j-1:-1:0).';
        coeff = b(j)*h^j/epsilon./factorial(powers);
        g = chol((coeff*coeff.')./(1+powers+powers.'),'lower');
        factors{end+1} = [g;zeros(n-j,j)]; %#ok<AGROW>
    end
end

function design = schedule(h,r,epsilon,factors,rows,count,grid,initialAlpha)
    n = numel(r);
    t = expm(diag(ones(n-1,1),1));
    scale = diag(epsilon./h.^(0:n-1));
    initial = n*diag((r./diag(scale)).^2);
    assert(all(isfinite(initial),'all') && all(diag(initial)>0), ...
        'nrmmEllipsoid:prior','Initial shape is outside numerical range.');
    directions = rows*scale/epsilon;
    best = Inf;
    for alpha = grid
        [p,weights] = directionalSdp(t,factors,directions,alpha);
        % A finite transition uses tight intermediate shapes. Enlarge the
        % final invariant shape only as needed for the last inclusion.
        allocation = repmat(weights,count+1,1);
        if ~isempty(initialAlpha)
            allocation(1,1) = initialAlpha;
            allocation(1,2:end) = weights(2:end)*((1-initialAlpha)/(1-alpha));
        end
        prior = initial;
        for k = 1:count
            step = recover(prior,t,factors,allocation(k,:));
            prior = step.pi;
        end
        inflation = max(1,max(eig(prior,p))*(1+1e-9));
        terminal = inflation*p;
        cost = max(diag(directions*terminal*directions.'));
        if cost<best
            best = cost;
            selected = allocation;
            steady = terminal;
            design.inflation = inflation;
        end
    end
    design.prior = n*diag(r.^2);
    design.weights = selected(end,:);
    design.directionRadii = epsilon*sqrt(diag(directions*steady*directions.'));
    design.invariant = symmetric(scale*steady*scale);
    chol(design.invariant);
    prior = initial;
    for k = 1:count+1
        if k==count+1,prior = steady;end
        step = recover(prior,t,factors,selected(k,:));
        step.weights = selected(k,:);
        if k>=count
            assert(max(eig(step.pi,steady))<=1 && all(isfinite(steady),'all'), ...
                'nrmmEllipsoid:inclusion','Transition or steady LMI failed. Recompute the design.');
        end
        prior = step.pi;
        step.pi = symmetric(scale*step.pi*scale);
        step.m = symmetric(scale*step.m*scale);
        step.gain = scale*step.gain/epsilon;
        step.s = epsilon^2*step.s;
        step.noise = epsilon^2/step.weights(end);
        chol(step.pi);
        design.phase(k) = step;
    end
end

function step = recover(p,t,factors,weights)
    m = t*p*t.'/weights(1);
    for j = 1:numel(factors)
        m = m+factors{j}*factors{j}.'/weights(j+1);
    end
    step.m = symmetric(m);
    step.s = m(1,1)+1/weights(end);
    step.gain = step.m(:,1)/step.s;
    d = eye(size(p));
    d(:,1) = d(:,1)-step.gain;
    step.pi = symmetric(d*step.m*d.'+step.gain*step.gain.'/weights(end));
end

function [p,weights] = directionalSdp(t,factors,rows,alpha)
    n = size(t,1);
    m = numel(factors);
    if m==0
        % Solve the equality in information coordinates.
        h = eye(1,n);
        a = t\eye(n);
        w = reshape((eye(n^2)-alpha*kron(a.',a.'))\reshape((1-alpha)*(h.'*h),[],1),n,n);
        p = symmetric(w\eye(n));
        weights = [alpha 1-alpha];
        % Give the equality solution strict slack via its fixed gain.
        % F L F' + I = L implies that P + delta L is a supersolution.
        step = recover(p,t,factors,weights);
        f = (eye(n)-step.gain*h)*t/sqrt(alpha);
        slack = reshape((eye(n^2)-kron(f,f))\reshape(eye(n),[],1),n,n);
        p = symmetric(p+1e-10*slack);
        return
    end
    widths = cellfun(@(g) size(g,2),factors);
    a = [t factors{:}];
    beta = (1-alpha)/(m+1);
    seed = comparison(t,a(:,n+1:end)*a(:,n+1:end).'/beta,alpha,1/beta);
    % Whiten the strictly feasible starting point. Decision coordinates
    % are the lower triangle of W, m independent weights and t.
    root = chol(seed,'lower');
    a = root\a;
    a(:,1:n) = a(:,1:n)*root;
    sensor = root(1,:)*a;
    radius = max(vecnorm(rows*root,2,2));
    rows = rows*root/radius;
    mask = tril(true(n));
    unit = eye(n);
    x = [unit(mask);ones(m,1);2];
    block = @(v) constraints(v,mask,alpha,beta,widths,a,sensor,rows);
    x = minimizeBarrier(block,x);
    w = unpack(x,mask);
    p = symmetric(root*(w\root.'));
    b = beta*x(end-m:end-1).';
    weights = [alpha b 1-alpha-sum(b)];
    assert(all(weights>0),'nrmmEllipsoid:weights','Nonpositive design weights.');
end

function p = comparison(t,q,alpha,noise)
    % A deadbeat gain gives a strict feasible seed by a finite sum.
    n = size(t,1);
    g = [1;1];
    if n==3,g = [1;1.5;1];end
    d = eye(n);
    d(:,1) = d(:,1)-g;
    f = d*t;
    c = d*q*d.'+noise*(g*g.')+eye(n);
    p = c;
    for k = 2:n
        p = c+f*p*f.'/alpha;
    end
    p = symmetric(p);
end

function w = unpack(x,mask)
    w = zeros(size(mask));
    w(mask) = x(1:nnz(mask));
    w = w+tril(w,-1).';
end

function f = constraints(x,mask,alpha,beta,widths,a,sensor,rows)
    w = unpack(x,mask);
    b = beta*x(end-numel(widths):end-1).';
    gamma = 1-alpha-sum(b);
    d = blkdiag(alpha*w,diag(repelem(b,widths)));
    lmi = d+gamma*(sensor.'*sensor)-a.'*w*a;
    f = blkdiag(w,diag([b gamma]),symmetric(lmi));
    for row = rows.'
        f = blkdiag(f,[x(end) row.';row w]);
    end
end

function x = minimizeBarrier(block,x)
    % Newton steps on t - mu log det(F(x)), with a feasible line search.
    origin = block(zeros(size(x)));
    basis = eye(numel(x));
    gradient = zeros(numel(origin),numel(x));
    for j = 1:numel(x)
        gradient(:,j) = reshape(block(basis(:,j))-origin,[],1);
    end
    jac = zeros(size(gradient));
    g = zeros(size(x));
    for mu = 10.^(0:-1:-7)
        for iteration = 1:80
            [r,flag] = chol(block(x));
            assert(flag==0,'nrmmEllipsoid:sdp','Lost strict feasibility.');
            for j = 1:numel(x)
                b = r.'\reshape(gradient(:,j),size(r))/r;
                jac(:,j) = b(:);
                g(j,1) = -trace(b);
            end
            g(end) = g(end)+1/mu;
            % QR avoids forming the normal equations near the cone boundary.
            [~,factor] = qr(jac,0);
            step = -(factor\(factor.'\g));
            if -g.'*step<1e-8,break;end
            scale = 1;
            while scale>eps
                y = x+scale*step;
                [trial,flag] = chol(block(y));
                if ~flag && (y(end)-x(end))/mu-2*sum(log(diag(trial)./diag(r)))<=0.01*scale*(g.'*step)
                    x = y;
                    break
                end
                scale = scale/2;
            end
            if scale<=eps,break;end
        end
    end
end

function y = symmetric(x)
    y = (x+x.')/2;
end
