function [summary, trials] = benchmarkCovariantHighGain(maneuvers)
%benchmarkCovariantHighGain Replay two conditional high-gain observers.
%   [summary,trials] = benchmarkCovariantHighGain() compares the standalone
%   geometric runtime with a different readout of its saved moments and a
%   joint ego and target design. The experiment covers a moving target.
%   All four paths use the same position, rate and acceleration samples.
%   No point estimate here supplies a controller uncertainty certificate.
%   See report/JORDAN_OBSERVER_PREDICTIVE_OCCUPANCY.md for the derivation.

    arguments
        maneuvers (1,:) string {mustBeNonempty, ...
            mustBeMember(maneuvers,["retained","straight","aggressive"])} = ...
            ["retained","straight","aggressive"]
    end

    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'estimator'),fullfile(root,'config'));
    cfg = nrmmTrackingConfig();
    cfg.runtime.samplePeriod = 1/80;
    cfg.runtime.integrationStepMaximum = 1/400;
    design.egoPole = 2.5;                   % 1/s
    design.targetPole = cfg.geometric.targetBandwidth;
    design.yawGain = 1;                     % 1/s
    design.alignmentScale = 0.05;           % m
    design.rearDistance = cfg.ego.yaw.rearAxleDistance;
    domain = cfg.target.domain;
    pole = design.targetPole;
    design.turnLimit = sin(domain.sideslipMaximum)/domain.rearAxleDistance ...
        *hypot(domain.speedMaximum/pole,domain.scalarAccelerationMaximum/pole^2);

    methods = ["current","sameMoments","joint","withoutLateralCue"];
    seeds = [0,7,17,23];
    metrics = {'egoVelocityRmse','egoYawRmse','relativePositionRmse', ...
        'targetVelocityRmse','targetAccelerationRmse','center1sRmse'};
    rows = cell(numel(maneuvers),numel(seeds));
    for j = 1:numel(maneuvers)
        for k = 1:numel(seeds)
            [run,moments] = captureRun(cfg,maneuvers(j),seeds(k));
            ref = run.estimate;
            current = [planar(ref.egoState(:,[2,5])),ref.egoYaw, ...
                planar(ref.targetState(:,1:2)),planar(ref.targetState(:,3:4)), ...
                planar(ref.targetState(:,5:6))];
            same = current;
            % The linear map takes four unit-mass filter states to [B;Q].
            chain = [3 -3 1 0;3 -5 2 0;1 -2 1 0;0 0 1 -1]*moments;
            for n = 2:size(moments,2)
                [same(n,3),same(n,4),same(n,5)] = readTarget(chain(:,n),design);
            end
            estimates = {current,same,replay(run,design,true),replay(run,design,false)};
            scores = zeros(numel(methods),numel(metrics));
            for n = 1:numel(methods)
                scores(n,:) = score(estimates{n},run.truth);
            end
            rows{j,k} = [table(repmat(maneuvers(j),numel(methods),1),methods.', ...
                repmat(seeds(k),numel(methods),1), ...
                'VariableNames',{'maneuver','method','seed'}), ...
                array2table(scores,'VariableNames',metrics)];
        end
    end
    trials = vertcat(rows{:});
    % Seed zero labels the separate noise-free run. All scored windows for
    % each metric have the same length, so pool squared RMSEs across seeds.
    summary = trials(trials.seed==0,{'maneuver','method'});
    summary = [summary,array2table(zeros(height(summary),numel(metrics)),'VariableNames',metrics)];
    for j = 1:height(summary)
        selected = trials.maneuver==summary.maneuver(j) & ...
            trials.method==summary.method(j) & trials.seed~=0;
        summary{j,metrics} = sqrt(mean(trials{selected,metrics}.^2,1));
    end
end

function [run,moments] = captureRun(cfg,maneuver,seed)
    noise = "boundedUniform";
    if seed==0
        noise = "none";
    end
    duration = 12;
    moments = complex(zeros(4,1+round(duration/cfg.runtime.samplePeriod)));
    index = 1;
    run = runOnlineNrmmComplexManeuverScenario('Config',cfg,'EgoManeuver',maneuver, ...
        'Duration',duration,'Plot',false,'Report',false,'Seed',seed, ...
        'NoiseModel',noise,'RuntimeFunction',@capture);
    assert(index==size(moments,2),'Missing sampled observer state.');

    function varargout = capture(action,varargin)
        [varargout{1:nargout}] = onlineNrmmTrackingRuntime(action,varargin{:});
        if string(action)=="step"
            index = index+1;
            moments(:,index) = planar(varargout{2}.kkl.z.');
        end
    end
end

function data = replay(run,d,useLateralCue)
    samples = run.measurements;
    position = planar(samples.gpsPosition);
    radar = planar(samples.radarRelativePosition);
    acceleration = planar(samples.bodyAcceleration);
    yaw = run.initialEstimate.egoYaw;
    velocity = exp(1i*yaw)*planar(run.initialEstimate.egoBodyVelocity.');
    % Ego base, acceleration response, heading, target base, extra filter,
    % then predicted GNSS and radar positions. All vector channels are complex.
    x = [position(1);velocity/d.egoPole;0;0;yaw;radar(1);0;0;0;position(1);radar(1)];
    period = run.config.runtime.samplePeriod;
    count = ceil(period/run.config.runtime.integrationStepMaximum);
    h = period/count;
    data = complex(zeros(numel(position),5));
    for k = 1:numel(position)
        % Score the preceding interval before incorporating the next samples.
        s = exp(1i*real(x(5)));
        [rho,q,a] = readTarget(x(6:9),d);
        data(k,:) = [d.egoPole*(x(2)+s*x(4)),x(5),rho,q,a];
        if k==numel(position)
            break
        end
        x(10:11) = [position(k);radar(k)];
        measured = {acceleration(k),samples.yawRate(k),d,useLateralCue};
        for j = 1:count
            k1 = flow(x,measured{:});
            k2 = flow(x+h*k1/2,measured{:});
            k3 = flow(x+h*k2/2,measured{:});
            k4 = flow(x+h*k3,measured{:});
            x = x+h*(k1+2*k2+2*k3+k4)/6;
        end
    end
end

function dx = flow(x,accel,rate,d,useLateralCue)
    le = d.egoPole;
    lt = d.targetPole;
    s = exp(1i*real(x(5)));
    world = le*(x(2)+s*x(4));
    body = conj(s)*world;
    dp = x(10)-x(1);
    alignment = conj(x(3))*dp;
    weight = abs(x(3))^2+d.alignmentScale^2;
    if useLateralCue
        % This kinematic relation is exact for the scenario's ego model.
        % Choose the forward branch of the residual velocity in body axes.
        lateral = d.rearDistance*rate/le-imag(x(4));
        lever = sqrt(max(0,abs(x(2))^2-lateral^2))+1i*lateral;
        alignment = alignment+conj(lever)*x(2);
        weight = weight+abs(lever)^2;
    end
    dr = x(11)-x(6);
    [~,q] = readTarget(x(6:9),d);
    dx = [le*(x(2)+2*dp);le*dp; ...
        le*(x(4)-2*x(3));accel/le-le*x(3); ...
        rate+d.yawGain*imag(conj(s)*alignment)/weight; ...
        lt*(x(7)+3*dr)-body;lt*(x(8)+3*dr);lt*dr; ...
        lt*(x(7)-3*x(8)-x(9));world;q-body];
    rotating = [3,4,6:9,11];
    dx(rotating) = dx(rotating)-1i*rate*x(rotating);
end

function [rho,q,a] = readTarget(z,d)
    % Conditional estimate B + i*turn*(cos(phi)*C + sin(phi)*D).
    % A single scalar filter z(4) suffices for both sensitivity columns.
    base = z(1:3);
    c = [z(3);3*z(3)-z(1);3*z(3)-z(2)];
    f = [c(3)+3*z(4);6*z(4);-z(1)+3*z(2)-6*z(3)+3*z(4)];
    % Local point iteration initialized at cruise. Clipping a nominal iterate
    % supplies no reason to exclude any other physical motion.
    phi = 0;
    turn = 0;
    for j = 1:5
        g = cos(phi);
        h = sin(phi);
        x = base+1i*turn*(g*c+h*f);
        if abs(z(2))<=1e-10
            break
        end
        step = (g*x(3)-h*x(2))/z(2);
        phi = max(-pi/2,min(pi/2,phi+real(step)));
        turn = max(-d.turnLimit,min(d.turnLimit,turn+imag(step)));
    end
    g = cos(phi);
    h = sin(phi);
    x = base+1i*turn*(g*c+h*f);
    rho = x(1);
    w = g*x(2)+h*x(3)+1i*turn*rho;
    q = d.targetPole*g*w;
    a = d.targetPole^2*(h+1i*g^2*turn)*w;
end

function scores = score(data,truth)
    yaw = real(data(:,2));
    rotation = exp(1i*yaw);
    relative = truth.targetTransformedState;
    q = data(:,4);
    a = data(:,5);
    keep = truth.time>=2;
    errors = [data(:,1)-planar(truth.egoVelocity), ...
        angle(rotation.*exp(-1i*truth.egoYaw)),data(:,3)-planar(relative(:,1:2)), ...
        rotation.*q-planar(truth.targetVelocity),a-planar(relative(:,5:6))];
    % Compare each one-second center forecast directly to a later truth
    % sample, expressed in the true ego frame frozen at the query time.
    dt = truth.time(2)-truth.time(1);
    lag = round(1/dt);
    now = find(keep & truth.time<=truth.time(end)-1);
    speed = abs(q(now));
    assert(all(speed>0),'This replay evaluates moving point estimates only.');
    direction = q(now)./speed;
    along = conj(direction).*a(now);
    curvature = imag(along)./speed.^2;
    duration = ones(size(speed));
    stops = speed+real(along)<0;
    duration(stops) = -speed(stops)./real(along(stops));
    arc = duration.*(speed+0.5*duration.*real(along));
    half = 0.5*curvature.*arc;
    chord = arc;
    turning = half~=0;
    chord(turning) = chord(turning).*sin(half(turning))./half(turning);
    predicted = data(now,3)+direction.*chord.*exp(1i*half);
    actual = exp(-1i*truth.egoYaw(now)).*planar( ...
        truth.targetPosition(now+lag,:)-truth.egoPosition(now,:));
    scores = sqrt([mean(abs(errors(keep,:)).^2,1),mean(abs(predicted-actual).^2)]);
    assert(all(isfinite(scores)),'Nonfinite estimate in the scored interval.');
end

function z = planar(x)
    z = complex(x(:,1),x(:,2));
end
