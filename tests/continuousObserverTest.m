classdef continuousObserverTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["src/config","src/estimator","src/controller"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
        end
    end

    methods (Test)
        function mismatchBoundsPositionAndMomentDuringTurn(testCase)
            schedule = struct('center',.13125+.25286i,'bound',.24,'duration',.5,'forward',true);
            [~,position] = nrmmTargetParameters.heldMoment(schedule,.5,0);
            [coef,moment] = nrmmTargetParameters.heldMoment(schedule,.5,1);
            testCase.verifyEqual(position,.005083119797,'AbsTol',1e-12);
            testCase.verifyEqual(moment,.03575027927,'AbsTol',1e-12);
            exact = nrmmTargetParameters.moment([1.6/19 1.6/19;.209 .209],.5,1);
            testCase.verifyLessThan(abs((exact-coef)*(1.6+3.971i)),moment);
            box = [1.4/21 1.6/19;.171 .231];
            o.x = [0;0;1.5+4i];
            o.rx = [0;0;1];
            floor = nrmmTargetParameters.signedAcceleration(box,o,schedule,.5,1i,0,18.25);
            testCase.verifyGreaterThan(floor,1.5);
            unknown = nrmmTargetParameters.signedAcceleration(box,o,schedule,.5,1i,2,18.25);
            testCase.verifyLessThanOrEqual(unknown,-5);
        end

        function bothOfflineMetricsPassThePhysicalLmi(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            testCase.verifyLessThan(max(eig(flowLmi(cfg.flow.radar))),0);
            testCase.verifyLessThan(max(eig(flowLmi(cfg.flow.ego))),0);
            testCase.verifyGreaterThan(cfg.flow.radar.epsilon,cfg.radarError);
            testCase.verifyGreaterThan(cfg.flow.ego.epsilon,cfg.positionError);
        end

        function staleSensorBoundsInvalidateDesign(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            cfg.positionError = 0.1;
            testCase.verifyError(@() initial(cfg,1,.1),'nrmmFlow:design');
        end

        function saturationLeavesUnknownHeadingUnresolved(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),0,1);
            frame = reading();
            frame.tire = validTire();
            frame.tire.capacity = 0;
            [~,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            testCase.verifyEqual(o.headingChord,2,'AbsTol',1e-12);
            testCase.verifyFalse(o.resolved);
        end

        function measuredMomentObeysAllContinuousSupportRows(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = initial(cfg,1,.01);
            frame = reading();
            frame.relativePosition(1) = 25.03;
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            rows = [1 0 0;1 1 0;cfg.flow.radar.reference];
            [bounds,lower] = terminalSafeSet.continuousInnovationRows(o.freeCenter, ...
                cfg.flow.radar,.05,1,rows,zeros(3,1),o.windowBudget,o.schedule.center);
            x = real(o.normalizedInnovation);
            envelope = bounds(:,1)+bounds(:,2)*x-bounds(:,4)*sqrt(1-x^2);
            actual = real(rows*next.x)-vecnorm(chol(next.p)*rows.').';
            testCase.verifyEqual(bounds(3,4),sqrt(o.windowBudget*rows(3,:)*cfg.flow.radar.p*rows(3,:)'),'AbsTol',1e-10);
            testCase.verifyGreaterThan(x,0);
            testCase.verifyGreaterThanOrEqual(actual+1e-10,envelope);
            testCase.verifyGreaterThanOrEqual(envelope+1e-10,lower);
        end

        function impossibleResidualCannotBeClamped(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),1,.01);
            frame = reading();
            frame.relativePosition(1) = 100;
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidStep",state,frame), ...
                'nrmmFlow:inconsistent');
        end

        function outOfRangeIntermediateFixCannotUseDesignLimit(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),1,.01);
            frame = reading();
            frame.durations = [.025 .025];
            frame.acceleration = zeros(2);
            frame.yawRate = [0 0];
            frame.fixes = [.25 .5;0 0;state.cfg.rangeMax+1 25;0 0];
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidStep",state,frame), ...
                'nrmmFlow:domain');
        end

        function missingIntermediateFixIsRejected(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),1,.01);
            frame = reading();
            frame.acceleration = zeros(2);
            frame.durations = [.025 .025];
            frame.yawRate = [0 0];
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidStep",state,frame), ...
                'nrmmFlow:fixes');
        end

        function missingAdmissionPriorIsRejected(testCase)
            frame = reading();
            frame.radarAvailable = true;
            block = struct('kind',"jointSensorBlock-v1",'samples',frame, ...
                'time',frame.time,'heldInput',zeros(2,1));
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],[],[]), ...
                'collisionAvoidanceController:missingInitialInformation');
            block.ellipsoidPrior = struct();
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],[],[]), ...
                'ellipsoidPcbf:prior');
        end
    end
end

function result = flowLmi(d)
    n = numel(d.gain);
    chain = diag(ones(n-1,1),1);
    h = eye(1,n);
    top = chain'*d.w+d.w*chain+d.alpha*d.w-d.chi*(h'*h);
    cross = d.w*diag(d.limits);
    result = [top cross;cross' -diag(d.beta)];
end

function state = initial(cfg,q,chord)
    state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;0], ...
        [.05;.1;.1],[0;10;q],[.04;.1;chord],cfg);
end

function frame = reading()
    frame = struct('time',.05,'durations',.05,'position',[.5;0], ...
        'relativePosition',[25;0],'acceleration',[0;0],'yawRate',0);
end

function tire = validTire()
    tire = struct('mass',1650,'lf',1.4,'lr',1.65,'sideslip',.25,'steer',0, ...
        'minimum',4,'front',0,'capacity',6000,'stiffness',96000);
end
