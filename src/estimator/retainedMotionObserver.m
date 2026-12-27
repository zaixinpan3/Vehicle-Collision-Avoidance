classdef retainedMotionObserver
%retainedMotionObserver Continuous relative observer and optional ego refinement.
% Planar signals are complex. The inertial origin is fixed through handoff.
    methods (Static)
        function observer = design(c,rates)
            % Offline Lyapunov design. Rates are energy decay candidates (1/s).
            % Use one set of gains for the full run, including its history.
            validateattributes(rates,{'double'},{'row','nonempty','real','positive','finite'});
            validateattributes(c.noise,{'double'},{'size',[4 1],'positive','real','finite'});
            validateattributes(c.historySeconds,{'double'},{'scalar','nonnegative','real','finite'});
            t = c.steps*c.h;
            h = c.h;
            aMax = c.egoAcceleration+c.noise(2);
            initial = [c.noise(4);c.relativeSpeed;c.targetAcceleration];
            domain = [c.range;c.relativeSpeed;c.targetAcceleration];
            forcing = [0;c.noise(2);c.jerk];
            persistent lastKey lastDesign
            key = {rates,c.noise,t,h,c.historySeconds,aMax,domain,forcing};
            if isequal(key,lastKey)
                observer = lastDesign;
                return
            end
            root = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'solver');
            oldPath = path;
            cleanup = onCleanup(@() path(oldPath)); %#ok<NASGU>
            if isempty(which('sdpvar')),addpath(genpath(fullfile(root,'YALMIP')));end
            if isempty(which('sedumi')),addpath(genpath(fullfile(root,'sedumi')));end
            assert(~isempty(which('sdpvar')) && ~isempty(which('sedumi')), ...
                'retainedPcbf:solver','Offline observer design requires YALMIP and SeDuMi.');
            % The three Bernstein rows enclose every position forecast.
            % Multiplying velocity by h puts both outputs in metres.
            rows = [1 0 0;1 t/2 0;1 t t^2/2;0 h 0;0 h h*t];
            bounds = forcing+c.noise(3)*domain;
            relative = forecastMetric(c.noise(4),bounds,rows,rates,initial,c.historySeconds);
            [relative.reserveRatePerS,relative.processMetric] = ...
                nrmmContinuousObserver.reserveRate(relative.w,relative.rate,1);
            relative.processCap = min(relative.penalty.'*bounds.^2, ...
                nrmmContinuousObserver.radarBox(relative.processMetric,bounds));
            p = relative.p;
            % L_u is componentwise nonnegative, so the triangle inequality
            % gives this lower bound on the unit-level radius curvature.
            relative.curvature = min(p(:,3)./sqrt(diag(p)));
            % The ego objective concerns only the translation filter.
            % Online propagation uses the actual filtered IMU signal U.
            uRef = aMax*[t^2/2;t];
            ego = forecastMetric(c.noise(1),[0;c.noise(2)]+c.noise(3)*uRef, ...
                [1 0;1 t;0 h],rates,zeros(2,1),0);
            % At constant heading and acceleration, K(2)*U(1) tends to a_m.
            sigma = (aMax/ego.gain(2))^2/ego.rate;
            observer = struct('relative',relative,'ego',ego,'sigma',sigma);
            lastKey = key;
            lastDesign = observer;
        end

        function state = initialize(p,rho,velocity,velocityError,c)
            % Use the position fixes, a bounded inertial velocity and no heading prior.
            r = [c.noise(4);c.relativeSpeed;c.targetAcceleration];
            assert(isfield(c.observer.relative,'processCap') && ...
                isfield(c.observer.relative,'processMetric'),'retainedPcbf:observerDesign', ...
                'Regenerate the relative observer design before initialization.');
            state = [rho;0;0;r.'*abs(c.observer.relative.w)*r];
            if c.useEgo
                r = [c.noise(1);velocityError];
                level = r.'*abs(c.observer.ego.w)*r+c.observer.sigma;
                state = [state;p;velocity;0;0;0;level];
            end
        end

        function rate = derivative(state,p,rho,acceleration,gyro,c)
            % Inputs are GNSS position (m), radar position (m), body IMU
            % acceleration (m/s^2) and yaw rate (rad/s) at the same instant.
            r = c.observer.relative;
            x = state(1:3);
            innovation = rho-x(1);
            % Replacing the estimate by the true state adds a skew term
            % to the energy derivative. Each entire supply is valid.
            forcing = [0;c.noise(2);c.jerk];
            bounds = forcing+c.noise(3)*abs(x);
            supply = min([r.processCap, r.penalty.'*bounds.^2, ...
                nrmmContinuousObserver.radarBox(r.processMetric,bounds)]);
            loss = nrmmContinuousObserver.dissipationLoss( ...
                state(4),supply,r.reserveRatePerS);
            rate = [r.chain*x-1i*gyro*x-[0;acceleration;0]+r.gain*innovation; ...
                -r.rate*state(4)+c.noise(4)^2+supply-abs(innovation)^2-loss];
            if ~c.useEgo,return;end
            e = c.observer.ego;
            sigma = c.observer.sigma;
            z = state(5:6);
            u = state(7:8);
            q = state(9);
            innovation = p-z(1)-u(1)*q;
            supply = e.penalty.'*([0;c.noise(2)]+c.noise(3)*abs(u)).^2;
            decay = min(e.rate,abs(u(1))^2/sigma);
            rate = [rate;e.chain*z+e.gain*(p-z(1)); ...
                e.chain*u-e.gain*u(1)+[0;acceleration]-1i*gyro*u; ...
                1i*gyro*q+conj(u(1))*innovation/sigma; ...
                -decay*state(10)+c.noise(1)^2+supply+ ...
                2*sigma*c.noise(3)*abs(q)-abs(innovation)^2];
        end

        function f = project(state,readout,n,t,c)
            % Absolute target lower projections by direction and lead time.
            % Use the same latent ego tangent for each endpoint of a forecast.
            assert(isreal(t) && isrow(t) && all(t>=0) && all(isfinite(state)) && ...
                state(4)>=0 && (~c.useEgo || state(10)>=0),'retainedPcbf:coverage', ...
                'Require nonnegative observer levels and forecast times.');
            n = n(:);
            assert(all(abs(abs(n)-1)<1e-10),'retainedPcbf:normal','Require unit normals.');
            x = state(1:3);
            p = state(4)*c.observer.relative.p;
            pos = complex(readout(1),readout(2));
            vel = complex(readout(4),readout(5));
            theta = readout(3);
            epsYaw = c.readout(3);
            projectCenter = @(z) real(conj(n)*z);
            arc = @(z) abs(z).*cos(min(pi,abs(angle(conj(n)*(exp(1i*theta)*z)))+epsYaw));
            width = @(l) sqrt(real(sum((l*p).*l,2))).';
            l = [ones(numel(t),1),t.',t.'.^2/2];
            dl = [zeros(numel(t),1),ones(numel(t),1),t.'];
            target = x.'*l.';
            speed = x.'*dl.';
            radius = width(l)+c.jerk*t.^3/6;
            rate = width(dl)+c.jerk*t.^2/2;
            f.direct = projectCenter(pos+vel*t)+arc(target)-c.readout(1)-t*c.readout(4)-radius;
            f.position = f.direct;
            f.velocity = projectCenter(vel)+arc(speed)-c.readout(4)-rate;
            f.acceleration = -arc(-x(3));
            f.curvature = sqrt(state(4))*c.observer.relative.curvature+c.jerk*t;
            f.speedCenter = vel+exp(1i*theta)*speed;
            f.speedRadius = c.readout(4)+rate+2*sin(epsYaw/2)*abs(speed);
            if ~c.useEgo,return;end
            % Ego estimates are expressed relative to the same fixed origin.
            g = l(:,1:2);
            dg = dl(:,1:2);
            q = state(9);
            tau = real(state(10));
            sigma = c.observer.sigma;
            bound = @(v,d) sqrt(tau*(real(sum((v*c.observer.ego.p).*v,2)).'+abs(d).^2/sigma));
            d = state(7:8).'*g.'+target;
            dv = state(8)+speed;
            f.ego = projectCenter(state(5:6).'*g.'+q*d)-bound(g,d)-radius;
            f.position = max(f.position,f.ego);
            f.velocity = max(f.velocity,projectCenter(state(6)+q*dv)-bound(dg,dv)-rate);
            f.acceleration = min(f.acceleration,projectCenter(q*x(3))+abs(x(3))*sqrt(tau/sigma));
        end
    end
end

function best = forecastMetric(epsilon,b,rows,rates,initial,historySeconds)
    % Scale the chain by position error and successive powers of a rate.
    % With unit energy after warmup, maximize inverse squared row radius.
    n = numel(b);
    chain = diag(ones(n-1,1),1);
    h = eye(n,1);
    options = sdpsettings('solver','sedumi','verbose',0);
    bestRadius = Inf;
    for rate = rates
        scale = max([rate;(b/epsilon).^(1./(1:n).')]);
        s = diag(epsilon*scale.^(0:n-1));
        a = s\chain*s;
        d = s\diag(b);
        outputs = rows*s;
        outputs = outputs/max(vecnorm(outputs,2,2));
        x = sdpvar(n,n,'symmetric');
        weights = sdpvar(n+1,1);
        precision = sdpvar(1);
        residual = weights(1)*(h*h.')-a.'*x-x*a-rate*x;
        block = [residual x*d;d.'*x diag(weights(2:end))];
        margin = 1e-7;
        constraints = [x>=margin*eye(n),weights>=margin, ...
            block>=margin*eye(2*n),sum(weights)<=rate];
        if historySeconds>0
            factor = exp(-rate*historySeconds);
            r = s\initial;
            constraints = [constraints, factor*(r.'*abs(x)*r)+ ...
                (1-factor)*sum(weights)/rate<=1]; %#ok<AGROW>
        end
        for row = outputs.'
            constraints = [constraints,x>=precision*(row*row.')]; %#ok<AGROW>
        end
        result = optimize(constraints,-precision,options);
        if ~ismember(result.problem,[0 4]),continue;end
        % Normalize the innovation coefficient to one. Suppress solver
        % roundoff before checking the physical LMI and recovering K.
        v = value(weights);
        chi = v(1)/epsilon^2;
        w = (s\value(x)/s)/chi;
        w = round((w+w.')/2,9,'significant');
        z = round(v(2:end)./(chi*b.^2),9,'significant');
        if any(~isfinite([w(:);z;chi])) || chi<=0 || any(z<=0),continue;end
        delta = h*h.'-chain.'*w-w*chain-rate*w;
        [~,badMetric] = chol(w);
        [~,badSupply] = chol([delta w;w diag(z)]);
        if badMetric || badSupply,continue;end
        p = w\eye(n);
        p = (p+p.')/2;
        if n==3 && any(p(:,3)<0),continue;end
        steady = (epsilon^2+z.'*b.^2)/rate;
        level = steady+exp(-rate*historySeconds)*max(0,initial.'*abs(w)*initial-steady);
        radius = sqrt(level*max(sum((rows*p).*rows,2)));
        if radius<bestRadius
            bestRadius = radius;
            best = struct('chain',chain,'w',w,'p',p,'gain',w\h, ...
                'rate',rate,'penalty',z,'designRadius',radius);
        end
    end
    assert(isfinite(bestRadius),'retainedPcbf:observerDesign','No verified observer LMI candidate.');
end
