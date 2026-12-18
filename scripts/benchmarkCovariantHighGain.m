function [summary, trials] = benchmarkCovariantHighGain(maneuvers)
%benchmarkCovariantHighGain Score the adopted runtime with matched sensor draws.
% The second run removes the lateral observation to expose heading ambiguity.
% Neither point errors nor controller coverage are inferred from the other.

    arguments
        maneuvers (1,:) string {mustBeNonempty, ...
            mustBeMember(maneuvers,["retained","straight","aggressive"])} = ...
            ["retained","straight","aggressive"]
    end

    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'src','estimator'),fullfile(root,'src','config'));
    cfg = nrmmTrackingConfig();
    cfg.runtime.samplePeriod = 1/80;
    cfg.runtime.integrationStepMaximum = 1/400;
    methods = ["joint","withoutLateralCue"];
    seeds = [0,7,17,23];
    metrics = {'egoVelocityRmse','egoYawRmse','relativePositionRmse', ...
        'targetVelocityRmse','targetAccelerationRmse','center1sRmse'};
    rows = cell(numel(maneuvers),numel(seeds));
    for j = 1:numel(maneuvers)
        for k = 1:numel(seeds)
            scores = zeros(numel(methods),numel(metrics));
            for n = 1:numel(methods)
                experiment = cfg;
                if methods(n)=="withoutLateralCue"
                    experiment.ego.yaw.singleTrackYawRateMismatchMaximum = Inf;
                end
                noise = "boundedUniform";
                if seeds(k)==0,noise = "none";end
                run = runOnlineNrmmComplexManeuverScenario('Config',experiment, ...
                    'EgoManeuver',maneuvers(j),'Duration',12,'Plot',false,'Report',false, ...
                    'Seed',seeds(k),'NoiseModel',noise);
                ref = run.estimate;
                data = [planar(ref.egoState(:,[2,5])),ref.egoYaw, ...
                    planar(ref.targetState(:,1:2)),planar(ref.targetState(:,3:4)), ...
                    planar(ref.targetState(:,5:6))];
                scores(n,:) = score(data,run.truth);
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
