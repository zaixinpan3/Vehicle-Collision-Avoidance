function result = compareDirectionalTubeMargins(horizons,curvatures)
%compareDirectionalTubeMargins Paired node margins on synthetic feedback replays.
% From the repository root, addpath('scripts') and run this function.
% The same guide, policy, normal, yaw slope and sensor design apply to all
% columns of a row. The comparison changes the uncertainty calculation only.
% Horizons count 50 ms holds. Signed target curvatures are in inverse meters.
    arguments
        horizons (1,:) double {mustBeInteger,mustBePositive} = [4 8 12 20]
        curvatures (1,:) double {mustBeFinite,mustBeReal} = [0 .0005 -.0005]
    end
    previousPath = path;
    restorePath = onCleanup(@() path(previousPath)); %#ok<NASGU>
    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'src','config'),fullfile(root,'src','controller'), ...
        fullfile(root,'src','estimator'));
    setupJointNlpSolver;
    bounds = nrmmEllipsoidConfig();
    bounds.positionError = 1e-4;
    bounds.radarError = 1e-4;
    bounds.accelerationError = .015;
    bounds.yawRateError = .0005;
    bounds.imuAccelerationMax = 5;
    tables = cell(numel(horizons),numel(curvatures));
    for k = 1:numel(curvatures)
        curve = curvatures(k);
        bounds.curvatureMax = 2*abs(curve);
        bounds.targetAccelerationMax = .1*(curve~=0);
        observer = nrmmContinuousDesign(bounds);
        for j = 1:numel(horizons)
            tables{j,k} = replay(observer,horizons(j),curve);
        end
    end
    result = vertcat(tables{:});
    if nargout==0
        disp(result(result.node==result.holds-1,:))
    end
end

function rows = replay(design,m,curve)
    cfg = collisionAvoidanceControllerConfig();
    cfg.outputFeedback.initializationSolveSeconds = 60;
    cfg.outputFeedback.maximumSolveSeconds = eps;
    cfg.outputFeedback.noiseBounds = 1e-4*ones(4,1);
    cfg.referenceSpeed = 10;
    c = struct('observer',design,'steps',m,'parameterRadius',zeros(4,1), ...
        'normal',[0;1],'terminalDomain',[-.017 .017;9.7 10.3;-.045 .045;-.021 .021]);
    prior = struct('contract',c,'s',5,'a',1i*curve*15^2,'b',10,'q',1, ...
        'rs',.001,'ra',.001,'rb',.001,'rq',.001);
    % Use outward turns for the paired margin comparison. The separate
    % interval replay keeps the original encounters, including rejections.
    start = [10;30*(1-2*(curve<0))];
    sample = struct('time',.05,'position',[.5;0],'relativePosition',start, ...
        'acceleration',[0;0],'yawRate',0,'radarAvailable',true);
    block = struct('kind',"jointSensorBlock-v1",'time',sample.time, ...
        'heldInput',[0;0],'samples',sample,'ellipsoidPrior',prior,'proposedInput',[.003;-.025]);
    [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
    assert(all(contains(split(info.status," / "),"Solve_Succeeded")), ...
        'The admission projection must complete before the forced fallback.');
    p = state.storedPlan;
    block = rmfield(block,'ellipsoidPrior');
    h = cfg.controller.sampleTime;
    count = 32;
    x = [0;0;0;10;0;0];
    shape = [cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset(:)];
    obstacle = [cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
    o = onlineNrmmTrackingRuntime("ellipsoidOutput",state.observer);
    t = predictiveSafetyGeometry.ellipsoidForecast(state.observer,h*(0:m));
    data = marginComparison(p.tube.steps,design,t,o);
    truth = zeros(m,4);
    for j = 1:m
        step = p.tube.steps(j);
        [target,velocity,acceleration] = targetAt(start,(j-1)*h,curve,design.rearDistance);
        actual = predictiveSafetyGeometry.rectangleNumeric(x(1:3),shape,target,obstacle);
        rotation = exp(-1i*x(3));
        rho = rotation*complex(target(1)-x(1),target(2)-x(2));
        error = [rho;rotation*velocity-complex(x(4),x(5));rotation*acceleration]-state.observer.x;
        storage = real(error'*design.flow.radar.w*error);
        tracking = norm(chol(step.metric)*(state.storedPlan.readout-p.nominal(:,j)));
        assert(storage<=step.estimation+1e-9 && tracking<=step.tracking+1e-9)
        assert(all(abs(state.storedPlan.readout-x)<=step.readout+1e-9))
        assert(p.gaps(j)<=actual+1e-9 && all(abs(u-p.originalInputs(:,j))<=step.margin+1e-12))
        assert(j==1 || info.source=="suffix")
        truth(j,:) = [storage tracking p.gaps(j) actual];
        block.heldInput = u;
        block.time = p.times(j+1);
        dx = nonlinearBicycleModel.fialaDerivative(x,u,cfg);
        acc = dx(4:5)+x(6)*[-x(5);x(4)];
        for k = 1:count
            old = [x(6);acc];
            x = nonlinearBicycleModel.fialaSample(x,u,cfg,h/count);
            dx = nonlinearBicycleModel.fialaDerivative(x,u,cfg);
            acc = dx(4:5)+x(6)*[-x(5);x(4)];
            assert(abs(x(6)-old(1))<=design.yawRateError && norm(acc-old(2:3))<=design.accelerationError)
            sample.time = block.time-(count-k)*(h/count);
            target = targetAt(start,sample.time-p.times(1),curve,design.rearDistance);
            sample.position = [.5;0]+x(1:2);
            sample.relativePosition = [cos(x(3)) sin(x(3));-sin(x(3)) cos(x(3))]*(target(1:2)-x(1:2));
            sample.yawRate = x(6);
            sample.acceleration = acc;
            block.samples(k) = sample;
        end
        [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,state);
    end
    assert(info.source=="terminalNeutral" && all(u==0))
    rows = array2table([repmat([m curve],m,1) (0:m-1)' h*(0:m-1)' data truth], ...
        'VariableNames',{'holds','curvaturePerMeter','node','timeSeconds','globalStorage', ...
        'localStorage','readoutMeters','physicalMeters','globalJointMeters','localGeometryMeters', ...
        'independentRadarMeters','directionalMeters','observedStorage','observedTracking','certifiedGapMeters','plantGapMeters'});
end

function [pose,velocity,acceleration] = targetAt(start,time,curve,rear)
    phase = 15*curve*time;
    offset = 15*time;
    if curve~=0,offset = expm1(1i*phase)/(1i*curve);end
    pose = [start+[real(offset);imag(offset)];phase-asin(rear*curve)];
    velocity = 15*exp(1i*phase);
    acceleration = 1i*curve*15*velocity;
end

function data = marginComparison(steps,b,t,o)
    % Global-supply ablations with the same models and initial ellipsoid.
    m = numel(steps);
    h = b.sampleTime;
    r = b.flow.radar;
    storage = 1+(o.tau-1)*exp(-r.alpha*h*(0:m-1));
    initial = [0;0;0;o.rv;o.rv;b.yawRateError];
    sensor = zeros(6,m);
    sensor(:,1) = initial;
    allNoise = zeros(6,3,m);
    for j = 2:m
        time = h*(j-1);
        angle = time*b.yawRateError;
        radar = sqrt(storage(j)*diag(r.p));
        position = radar(1)+min(2,angle)*[b.rangeMax steps(j).distance]+t.kernelLoss(j);
        velocity = t.velocityRadius(j)+radar(2)+min(2,angle)*[b.targetSpeedMax t.speed(2,j)];
        radii = steps(j).radarRadii;
        independent = steps(j).noise+[radii(1);radii(1);0;radii(2);radii(2);0];
        allNoise(:,:,j) = [[position;position;angle angle;velocity;velocity;b.yawRateError*[1 1]], ...
            independent];
        sensor(:,j) = allNoise(:,1,j);
        sensor(1:2,j) = sensor(1:2,j)+t.observerRadius(j)+time*o.rv;
    end
    readout = 0;
    physical = 0;
    data = zeros(m,8);
    correlation = abs(r.p(1,2))/sqrt(r.p(1,1)*r.p(2,2));
    for j = 1:m
        step = steps(j);
        row = [step.normal.' step.yawSlope(1) zeros(1,3)];
        scale = norm(row/chol(step.metric));
        time = (j-1)*h;
        angle = time*b.yawRateError;
        first = scale*readout+sqrt(storage(j)*r.p(1,1)) ...
            +b.rangeMax*min(2,angle)+abs(step.yawSlope(1))*angle;
        second = scale*physical+t.radius(j)+time*o.rv;
        % Scalar support along each pulled-back row, independent of the
        % implementation's forward propagation of response columns.
        margins = repmat(step.sharedMargin(1)+step.arcMargin,1,3);
        saving = 0;
        for k = j-1:-1:1
            prior = steps(k);
            g = row*prior.gamma*prior.gain;
            noise = g.'.*allNoise(:,:,k);
            margins = margins+abs(row)*prior.error+vecnorm(noise(1:2,:))+abs(noise(3,:)) ...
                +vecnorm(noise(4:5,:))+abs(noise(6,:));
            x = norm(g(1:2))*prior.radarRadii(1);
            y = norm(g(4:5))*prior.radarRadii(2);
            saving = saving+x+y-sqrt(x^2+y^2+2*correlation*x*y);
            row = row*prior.phi+g;
        end
        margins(4) = margins(3)-saving;
        assert(abs(margins(4)-step.clearanceMargin(1))<=1e-10 && all(diff(margins)<=1e-10))
        data(j,:) = [storage(j) step.estimation first second margins];
        if j==m,break;end
        next = chol(step.nextMetric);
        readout = step.rho*readout+norm(abs(next)*(step.error+sensor(:,j+1)+abs(step.phi)*sensor(:,j)));
        if j==1
            physical = norm(abs(next*step.phi)*initial+abs(next)*step.error);
        else
            physical = step.rho*physical+norm(abs(next*step.gamma*step.gain)*sensor(:,j)+abs(next)*step.error);
        end
    end
end
