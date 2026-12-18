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
        function scheduledMetricCoversTurningVertices(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            r = cfg.flow.radar;
            c = zeros(6);
            c(1:3,1:3) = r.w(:,3)*[0 0 1];
            top = flowLmi(r);
            plus = (1+3i)*r.omegaMax*c;
            minus = (-1+3i)*r.omegaMax*c;
            testCase.verifyLessThan(max(eig(top+plus+plus')),0);
            testCase.verifyLessThan(max(eig(top+minus+minus')),0);
        end

        function coefficientExtremaIncludeInteriorStationaryPoints(testCase)
            [center,radius] = nrmmTargetParameters.generatorDisk([-2 2;-1 1]);
            testCase.verifyEqual(center,0,'AbsTol',1e-14);
            testCase.verifyEqual(radius,hypot(1,2.6),'AbsTol',1e-14);
            [center,radius] = nrmmTargetParameters.generatorDisk([1.4/21.8 1.6/19;.171 .2398]);
            testCase.verifyEqual(center,.131247745141921+.25286278677711i,'AbsTol',1e-14);
            testCase.verifyLessThan(radius*hypot(1.6,.2398*21.8),.24);
        end

        function arcMomentMatchesPositionAndTerminalVelocity(testCase)
            s = -.08;
            w = .17;
            g = nrmmTargetParameters.generator(s,w);
            testCase.verifyEqual(g*(s+1i*w),-w^2+3i*s*w,'AbsTol',1e-15);
            t = [0 .05 .5 2];
            [coef,width] = nrmmTargetParameters.moment([s s;w w],t,1);
            phase = w*t.*(1+s*t/2);
            direct = expm1(1i*phase)/(1i*w)+(1+s*t).*exp(1i*phase)-t-1;
            testCase.verifyEqual(coef*(s+1i*w),direct,'AbsTol',1e-14);
            testCase.verifyEqual(width,zeros(size(t)));
            testCase.verifyEqual(nrmmTargetParameters.generator(0,0),0);
            testCase.verifyEqual(nrmmTargetParameters.moment(zeros(2),t,1),t.*(1+t/2));
        end

        function motionBoxBoundsWholeHoldAndForecast(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = initial(cfg,1,.01);
            state.x(3) = 1+2i;
            state.p = diag([.001 .001 .001]);
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            box = nrmmTargetParameters.observe(o,cfg,[.09 .11;.19 .21]);
            [sched,next] = nrmmTargetParameters.hold(box,o,cfg);
            testCase.verifyNotEqual(sched.center,0);
            testCase.verifyLessThan(sched.bound,cfg.flow.jerk);
            point = [.1/1.005;.2*1.005];
            testCase.verifyLessThanOrEqual(next(:,1),point);
            testCase.verifyGreaterThanOrEqual(next(:,2),point);
            last = nrmmTargetParameters.generator(point(1),point(2));
            testCase.verifyLessThanOrEqual(abs(last-sched.center)*hypot(1,2*1.005^2),sched.bound);
            state.parameterBox = box;
            tube = predictiveSafetyGeometry.ellipsoidForecast(state,.5);
            truth = 25-5+10*expm1(.1025i)/.2i;
            testCase.verifyLessThanOrEqual(abs(tube.center-truth),tube.radius);
            testCase.verifyError(@() nrmmTargetParameters.observe(o,cfg,[2 3;2 3]), ...
                'nrmmFlow:parameters');
        end

        function scheduledInjectionAndGuardShareTheArc(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;1+2i], ...
                [1e-5;1e-5;1e-5],[0;10;1],[1e-5;1e-5;1e-5],cfg);
            frame = reading();
            phase = .2*.05*(1+.1*.05/2);
            position = 25-.5+10*expm1(1i*phase)/.2i;
            frame.relativePosition = [real(position);imag(position)];
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            g = o.schedule.center;
            testCase.verifyNotEqual(g,0);
            testCase.verifyEqual(o.freeCenter(3),exp(.05*g)*(1+2i),'AbsTol',1e-10);
            testCase.verifyEqual(next.parameterBox,o.parameterBox);
            law = struct('normal',1i,'resetBodyAxis',true,'h',.05,'lambda',1, ...
                'eta',.5,'moment',.05125,'threshold',0,'targetBound',cfg.flow.lc, ...
                'rows',[1 0 0;1 1 0;.5 .55 .05125]);
            summary = terminalSafeSet.directionalSummary(next,0,[0;0],law);
            [coef,err] = nrmmTargetParameters.moment(o.parameterBox,.05,1);
            row = [.5 .55 coef];
            offset = err*min(cfg.flow.lc,abs(o.x(3))+o.rx(3));
            expected = imag(row*o.x)-sqrt(real(row*o.p*row'))-offset;
            testCase.verifyEqual(summary(3),expected,'AbsTol',1e-11);
            bounds = terminalSafeSet.continuousInnovationRows(o.freeCenter,cfg.flow.radar, ...
                .05,1i,row,offset,o.windowBudget,g);
            x = imag(o.normalizedInnovation);
            envelope = bounds(1)+bounds(2)*x-bounds(4)*sqrt(1-x^2);
            testCase.verifyGreaterThanOrEqual(summary(3)+1e-10,envelope);
        end

        function unresolvedRatioUsesPhysicalIntegralWithoutDivision(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),0,1);
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            testCase.verifyFalse(o.resolved);
            [sched,prior] = nrmmTargetParameters.hold(o.parameterBox,o,state.cfg);
            testCase.verifyEqual(sched.center,0);
            testCase.verifyEmpty(prior);
            tube = predictiveSafetyGeometry.ellipsoidForecast(state,[0 .05]);
            testCase.verifyTrue(all(isfinite(tube.radius)));
            testCase.verifyGreaterThan(tube.radius(2),tube.observerRadius(2));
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

        function unexcitedHeadingRetainsGyroArcThroughTheCut(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            q = exp(1i*(pi-.002));
            state = initial(cfg,q,.01);
            frame = reading();
            frame.yawRate = .1;
            frame.relativePosition = 25*[cos(.005);-sin(.005)];
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            testCase.verifyEqual(o.heading,q*exp(.005i),'AbsTol',1e-12);
            testCase.verifyEqual(o.headingArc.radius,state.arc.radius+.05*cfg.yawRateError,'AbsTol',1e-12);
            testCase.verifyEqual(next.cPsi,0,'AbsTol',1e-12);
            testCase.verifyEqual(o.v,conj(o.heading)*10,'AbsTol',1e-10);
            testCase.verifyEqual(o.relativePosition,25*exp(-.005i),'AbsTol',1e-9);
        end

        function tireCueRecoversUnknownHeadingWithoutExcitation(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),0,1);
            frame = reading();
            frame.tire = validTire();
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            testCase.verifyGreaterThan(real(next.cPsi),0);
            testCase.verifyEqual(o.heading,1,'AbsTol',1e-12);
            testCase.verifyLessThan(o.headingArc.radius,.1);
            testCase.verifyLessThan(o.rv,1);
            testCase.verifyEqual(o.v,10,'AbsTol',1e-10);
        end

        function emptyIntersectionCannotAdmitANewAction(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),-1,.01);
            frame = reading();
            frame.tire = validTire();
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidStep",state,frame), ...
                'nrmmFlow:heading');
        end

        function saturationLeavesUnknownHeadingUnresolved(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),0,1);
            frame = reading();
            frame.tire = validTire();
            frame.tire.capacity = 0;
            [~,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            testCase.verifyEqual(o.headingArc.radius,pi,'AbsTol',1e-12);
            testCase.verifyFalse(o.resolved);
        end

        function motionUpdatesJointStateFromZeroHeadingInformation(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),0,1);
            frame = reading();
            frame.acceleration = [2;0];
            frame.position(1) = .5025;
            frame.relativePosition(1) = 24.9975;
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            truth = [.5025;10.1];
            e = truth-next.zE-next.u;
            storage = real(e'*state.cfg.flow.ego.w*e)+2*(abs(next.cPsi)-real(next.cPsi));
            testCase.verifyGreaterThan(real(next.cPsi),0);
            testCase.verifyLessThan(storage,o.egoTau);
            testCase.verifyLessThanOrEqual(abs(o.v-10.1),o.rv);
        end

        function measuredMomentObeysAllContinuousSupportRows(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = initial(cfg,1,.01);
            frame = reading();
            frame.relativePosition(1) = 25.03;
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            rows = [1 0 0;1 1 0;.5 .55 .05125];
            [bounds,lower] = terminalSafeSet.continuousInnovationRows(o.freeCenter, ...
                cfg.flow.radar,.05,1,rows,zeros(3,1),o.windowBudget,o.schedule.center);
            x = real(o.normalizedInnovation);
            envelope = bounds(:,1)+bounds(:,2)*x-bounds(:,4)*sqrt(1-x^2);
            actual = real(rows*next.x)-sqrt(diag(rows*next.p*rows'));
            testCase.verifyLessThan(o.tau,o.windowBudget);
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

        function freshAdmissionRetainsContinuousDesignAndTerminalWitness(testCase)
            % Exercise the planner seed without relying on solver timing.
            % The support is an assumed terminal contract for this unit test.
            cfg = collisionAvoidanceControllerConfig();
            cfg.outputFeedback.initializationSolveSeconds = eps;
            cfg.outputFeedback.noiseBounds = 1e-4*ones(4,1);
            cfg.referenceSpeed = 10;
            bounds = nrmmEllipsoidConfig();
            bounds.positionError = .0001;
            bounds.radarError = .0001;
            bounds.accelerationError = .0001;
            bounds.yawRateError = .0001;
            bounds.imuAccelerationMax = 1;
            bounds.curvatureMax = 0;
            bounds.targetAccelerationMax = 0;
            contract = struct('observer',nrmmContinuousDesign(bounds), ...
                'steps',1,'parameterRadius',zeros(4,1),'normal',[1;0], ...
                'terminalDomain',[-.2 .2;8 12;-1 1;-1 1],'egoSupport',4,'egoSlope',11);
            prior = struct('contract',contract,'s',5,'a',0,'b',10,'q',1, ...
                'rs',.001,'ra',.001,'rb',.001,'rq',.001);
            frame = reading();
            frame.radarAvailable = true;
            block = struct('kind',"jointSensorBlock-v1",'time',frame.time, ...
                'heldInput',zeros(2,1),'samples',frame,'ellipsoidPrior',prior);
            [~,~,info,next] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(info.source,"fresh");
            testCase.verifyTrue(next.storedPlan.terminal.valid);
            testCase.verifyEqual(next.observer.cfg.flow,contract.observer.flow);
            testCase.verifyEqual(next.observer.cPsi,0);
        end

        function controllerConsumesEveryFixBeforeShiftingStoredPlan(testCase)
            cfg = collisionAvoidanceControllerConfig();
            cfg.outputFeedback.maximumSolveSeconds = eps;
            old = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),0,1);
            plan = struct('terminal',struct('input',[0;0],'valid',true), ...
                'originalInputs',zeros(2,2),'inputs',zeros(2,2), ...
                'density',[.03 .03;.01 .01],'first',1);
            previous = struct('kind',"ellipsoidPcbf-v1",'configuration',cfg, ...
                'contract',struct('parameterRadius',zeros(4,1)), ...
                'observer',old,'storedPlan',plan,'appliedInput',zeros(2,1),'reference',[]);
            last = reading();
            last.radarAvailable = true;
            first = last;
            first.time = .025;
            first.position = [.25;0];
            first.relativePosition(1) = 25.02;
            block = struct('kind',"jointSensorBlock-v1",'time',.05, ...
                'heldInput',zeros(2,1),'samples',[first last]);
            [u,~,info,next] = collisionAvoidanceController(block,[],[],cfg,previous);
            testCase.verifyEqual(u,[0;0]);
            testCase.verifyEqual(info.source,"suffix");
            testCase.verifyEqual(info.pcbfValue,.0005,'AbsTol',1e-12);
            testCase.verifyLessThan(next.observer.arc.radius,.1);
            testCase.verifyGreaterThan(abs(next.observer.normalizedInnovation),1e-6);
            testCase.verifyEqual(next.storedPlan.first,2);
            block.samples(1).radarAvailable = false;
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,previous), ...
                'ellipsoidPcbf:frame');
        end

        function missingAdmissionPriorCannotSelectCompactControl(testCase)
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
