function [cases,holds] = verifyIntervalPolicies(replan,reserveMeters)
%verifyIntervalPolicies Replay synthetic turns and close perpendicular crossings.
% With replan=false, force fallback after admission. With replan=true,
% request a fresh QP on every available update. The optional reserve
% raises the terminal target while preserving each original hard floor.
% Keep the original encounters. A failed admission gets a summary row
% with no executed holds and missing clearance metrics.
    arguments
        replan (1,1) logical = false
        reserveMeters (1,1) double {mustBeFinite,mustBeNonnegative} = 0
    end
    originalPath = path;
    restore = onCleanup(@() path(originalPath)); %#ok<NASGU>
    addpath('src/config','src/controller','src/estimator')
    setupJointNlpSolver;
    b = nrmmEllipsoidConfig();
    b.positionError = 1e-4;
    b.radarError = 1e-4;
    b.accelerationError = .015;
    b.yawRateError = .0005;
    b.imuAccelerationMax = 5;
    cases = table;
    holds = table;
    for curve = [0 .0005 -.0005]
        b.curvatureMax = 2*abs(curve);
        b.targetAccelerationMax = .1*(curve~=0);
        design = nrmmContinuousDesign(b);
        tests = [4 0 .1 0;8 0 .1 0;12 0 .1 0;20 0 .1 0];
        if curve==0
            tests = [tests;12 1 .15 .05;12 1 .15 .16;16 1 .1 .04;16 1 .1 .12; ...
                16 1 .1 .25;16 1 .3 .12;16 1 .3 .25];
        end
        for test = tests.'
            [a,r] = runCase(design,curve,test,height(cases)+1,replan,reserveMeters);
            cases = [cases;a];
            holds = [holds;r];
        end
    end
end

function [summary,log] = runCase(design,curve,test,id,replan,reserveMeters)
    m = test(1);
    cross = test(2);
    d = test(3)+reserveMeters;
    gap = test(4);
    cfg = collisionAvoidanceControllerConfig();
    cfg.outputFeedback.initializationSolveSeconds = 60;
    cfg.outputFeedback.maximumSolveSeconds = eps;
    if replan,cfg.outputFeedback.maximumSolveSeconds = 60;end
    cfg.outputFeedback.noiseBounds = 1e-4*ones(4,1);
    cfg.outputFeedback.clearanceMeters = test(3);
    cfg.outputFeedback.clearanceReserveMeters = reserveMeters;
    cfg.referenceSpeed = 10;
    h = cfg.controller.sampleTime;
    start = [10;20];
    dir = 1;
    count = 32;
    if cross
        closest = .15+.15*(m==16);
        start = [-3.35-gap+10*closest;-3.35-gap-15*closest];
        dir = 1i;
        count = 256;
    end
    c = struct('observer',design,'steps',m,'parameterRadius',zeros(4,1), ...
        'normal',[-cross;1-cross],'terminalDomain',[-.017 .017;9.7 10.3;-.045 .045;-.021 .021]);
    if cross,c.terminalDomain = [-.2 .2;8 12;-.12 .12;-.08 .08];end
    prior = struct('contract',c,'s',15*dir-10,'a',1i*curve*15^2,'b',10,'q',1, ...
        'rs',.001,'ra',.001,'rb',.001,'rq',.001);
    sample = struct('time',.05,'position',[.5;0],'relativePosition',start, ...
        'acceleration',[0;0],'yawRate',0,'radarAvailable',true);
    block = struct('kind',"jointSensorBlock-v1",'time',sample.time, ...
        'heldInput',[0;0],'samples',sample,'ellipsoidPrior',prior,'proposedInput',[.003;-.025]);
    names = {'trial','holds','crossing','curvature','design','offset','samples', ...
        'peak','recoverySteps','minBound','minSample','maxCorrection','admissionStatus'};
    try
        [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
    catch exception
        if ~strcmp(exception.identifier,'ellipsoidPcbf:noCertificate'),rethrow(exception);end
        log = table;
        summary = table(id,m,cross,curve,d,gap,count,NaN,NaN,NaN,NaN,NaN, ...
            "noCertificate",'VariableNames',names);
        return
    end
    initial = info;
    initialTime = block.time;
    recovery = m*(info.pcbfValue>0);
    block = rmfield(block,'ellipsoidPrior');
    x = [0;0;0;10;0;0];
    shape = [cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset(:)];
    obstacle = [cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
    label = string(info.status);
    log = table;
    for j = 1:m
        plan = state.storedPlan;
        i = plan.first;
        step = plan.tube.steps(i);
        deficit = plan.tube.deficit(2*i-1:2*i,:)*[1;plan.originalInputs(:)];
        endpoints = d-deficit+step.interpolation;
        gapBound = plan.gaps(i);
        assert(abs(min(endpoints)-step.interpolation-gapBound)<1e-9)
        chord = 4*step.interpolation;
        exact = min(endpoints);
        if chord>0
            exact = exact-max(0,chord-abs(diff(endpoints)))^2/(4*chord);
        end
        block.heldInput = u;
        block.time = initialTime+j*h;
        poses = zeros(3,count+1);
        poses(:,1) = x(1:3);
        targets = zeros(11,count+1);
        targets(1:3,1) = arc(start,dir,curve,(j-1)*h,design.rearDistance);
        targets(8:11,:) = repmat(obstacle,1,count+1);
        dx = nonlinearBicycleModel.fialaDerivative(x,u,cfg);
        acc = dx(4:5)+x(6)*[-x(5);x(4)];
        for k=1:count
            prev = [x(6);acc];
            x = nonlinearBicycleModel.fialaSample(x,u,cfg,h/count);
            dx = nonlinearBicycleModel.fialaDerivative(x,u,cfg);
            acc = dx(4:5)+x(6)*[-x(5);x(4)];
            assert(abs(x(6)-prev(1))<=design.yawRateError && norm(acc-prev(2:3))<=design.accelerationError && x(4)>4)
            sample.time = block.time-(count-k)*(h/count);
            target = arc(start,dir,curve,sample.time-initialTime,design.rearDistance);
            poses(:,k+1) = x(1:3);
            targets(1:3,k+1) = target;
            sample.position = [.5;0]+x(1:2);
            sample.relativePosition = [cos(x(3)) sin(x(3));-sin(x(3)) cos(x(3))]*(target(1:2)-x(1:2));
            sample.yawRate = x(6);
            sample.acceleration = acc;
            block.samples(k) = sample;
        end
        g = predictiveSafetyGeometry.rectangleClearanceNumeric(poses,targets,shape);
        assert(min(g)>=max(gapBound,exact)-1e-8)
        fraction = (0:count)/count;
        required = d-info.pcbfValue*(1-fraction/max(1,info.deadlineSteps));
        assert(all(g(:).'>=required-1e-8) && min(required)>=test(3)-1e-10)
        assert(all(required>=d-initial.pcbfValue*(m-j+1-fraction)/m-1e-10))
        before = info;
        [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,state);
        assert(info.deadlineSteps==m-j)
        assert(info.pcbfValue<=before.pcbfValue*(m-j)/(m-j+1)+1e-10)
        if info.pcbfValue==0,recovery = min(recovery,j);end
        assert(j<m || info.pcbfValue==0)
        assert(replan || j==m || info.source=="suffix")
        log = [log;table(id,j,string(before.source),before.peak,before.pcbfValue, ...
            step.interpolation,step.accelerationTerms(2),gapBound,exact,min(g),nnz(step.usedPrior), ...
            'VariableNames',{'trial','holdNumber','source','peak','barrier','correction', ...
            'egoRotationMps2','certificate','chordMinimum','sampleMinimum','priorEndpoints'})];
    end
    if ~replan,assert(info.source=="terminalNeutral" && state.storedPlan.terminal.valid);end
    summary = table(id,m,cross,curve,d,gap,count,initial.peak,recovery, ...
        min(log.certificate),min(log.sampleMinimum),max(log.correction),label, ...
        'VariableNames',names);
end

function t = arc(start,dir,curve,time,rear)
    phase = 15*curve*time;
    z = dir*15*time;
    if curve~=0,z=dir*expm1(1i*phase)/(1i*curve);end
    t = [start+[real(z);imag(z)];angle(dir)+phase-asin(rear*curve)];
end
