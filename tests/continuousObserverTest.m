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
        function gyroCancellationUsesOnlyCompleteSupplies(testCase)
            design = struct('limits',ones(3,1),'beta',ones(3,1),'gamma',1);
            use = @nrmmContinuousObserver.radarSupply;
            % Physical [1 0 1] and estimated [0 1.2 0] cannot be spliced.
            testCase.verifyEqual(use(design,3,[0;1.2;0]),2.44,'AbsTol',1e-14);
            testCase.verifyEqual(use(design,3,[0;2;0]),3);
            design.limits(2) = 0;
            testCase.verifyEqual(use(design,3,[0;.1;0]),3);
            testCase.verifyEqual(use(design,3,[0;0;0]),1);
        end

        function designReportsWorstClearanceSupport(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            r = cfg.flow.radar;
            rows = [1 0 0;1 .05 .00125;1 .1 .005];
            testCase.verifyEqual(r.sampleCount,3);
            testCase.verifyEqual(r.rows,rows,'AbsTol',1e-14);
            testCase.verifyEqual(r.rowRadius,sqrt(max(diag(rows*r.p*rows'))),'AbsTol',1e-12);
            testCase.verifyEqual(r.gain,r.chi*r.p(:,1),'AbsTol',1e-12);
            testCase.verifyEqual(sum(r.beta)+r.gamma,r.alpha,'AbsTol',1e-12);
        end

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

        function zeroDriftHasContinuousMomentLimit(testCase)
            schedule = struct('center',0,'bound',3,'duration',.5);
            t = [0 1e-8 .5];
            [coef,loss] = nrmmTargetParameters.heldMoment(schedule,t,1);
            testCase.verifyEqual(coef,t+t.^2/2,'AbsTol',1e-15);
            testCase.verifyEqual(loss,3*(t.^2/2+t.^3/6),'AbsTol',1e-15);
            schedule.center = 2i;
            [turn,rotated] = nrmmTargetParameters.heldMoment(schedule,t,1);
            testCase.verifyEqual(rotated,loss,'AbsTol',1e-15);
            testCase.verifyEqual(turn(3),expm1(1i)/(2i)+(expm1(1i)-1i)/(2i)^2,'AbsTol',1e-14);
            testCase.verifyError(@() nrmmTargetParameters.heldMoment(schedule,.51,0), ...
                'MATLAB:notLessEqual');
        end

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


        function driftDiskAndZeroMotionAreExact(testCase)
            g = nrmmTargetParameters.generator(-.16,.22);
            testCase.verifyEqual(abs(g-.44i),.22,'AbsTol',1e-14);
            testCase.verifyEqual(g*(-.16+.22i),-.22^2-3i*.16*.22,'AbsTol',1e-14);
            testCase.verifyEqual(nrmmTargetParameters.generator(0,0),0);
            testCase.verifyEqual(nrmmTargetParameters.transition(0,.5),[1 .5 .125;0 1 .5;0 0 1]);
        end

        function currentReadoutBoundsTurnWithoutReusingPastBox(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;1+2i], ...
                1e-5*ones(3,1),[0;10;1],1e-5*ones(3,1),cfg);
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            testCase.verifyLessThanOrEqual(o.parameterBox(:,1),[.1;.2]);
            testCase.verifyGreaterThanOrEqual(o.parameterBox(:,2),[.1;.2]);
            sched = o.upcoming;
            last = nrmmTargetParameters.generator(.1/1.005,.2*1.005);
            testCase.verifyLessThanOrEqual(abs(last-sched.center)*hypot(1,2*1.005^2),sched.bound);
            [~,loss] = nrmmTargetParameters.prediction(o,cfg,[.05 .5],0);
            testCase.verifyLessThan(loss(4,1),loss(2,1));
            testCase.verifyEqual(loss(4,2),Inf);
            tube = predictiveSafetyGeometry.ellipsoidForecast(state,[.05 .5]);
            truth = 25-[.5 5]+10*expm1(1i*[.010025 .1025])/.2i;
            testCase.verifyLessThanOrEqual(abs(tube.center-truth),tube.radius);
            state.x(3) = 1-2i;
            shifted = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            testCase.verifyLessThan(shifted.parameterBox(2,2),0);
        end

        function scheduledInjectionUsesTheArc(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;1+2i], ...
                [1e-5;1e-5;1e-5],[0;10;1],[1e-5;1e-5;1e-5],cfg);
            frame = reading();
            frame.tire = validTire();
            phase = .2*.05*(1+.1*.05/2);
            position = 25-.5+10*expm1(1i*phase)/.2i;
            frame.relativePosition = [real(position);imag(position)];
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            g = o.schedule.center;
            testCase.verifyNotEqual(g,0);
            testCase.verifyEqual(o.freeCenter(3),exp(.05*g)*(1+2i),'AbsTol',1e-10);
            testCase.verifyFalse(isfield(next,'parameterBox'));
        end

        function unresolvedRatioUsesPhysicalIntegralWithoutDivision(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),0,1);
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            testCase.verifyFalse(o.resolved);
            sched = o.upcoming;
            testCase.verifyEqual(sched.center,0);
            testCase.verifyFalse(sched.forward);
            tube = predictiveSafetyGeometry.ellipsoidForecast(state,[0 .05]);
            testCase.verifyTrue(all(isfinite(tube.radius)));
            testCase.verifyGreaterThan(tube.radius(2),tube.observerRadius(2));
        end

        function measuredImuDefinesUninjectedCenterAcrossFixes(testCase)
            state = initial(nrmmContinuousDesign(nrmmEllipsoidConfig()),1,.01);
            frame = reading();
            frame.acceleration = [2 0;0 1];
            frame.yawRate = [0 0];
            frame.durations = [.02 .03];
            frame.fixes = [.2 .5;0 0;25 25;0 0];
            [~,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            testCase.verifyEqual(o.freeCenter,[25-.0016-.00045i;-.04-.03i;0],'AbsTol',1e-12);
        end


        function localSupplyAndInnovationTightenOversizedPrior(testCase)
            config = nrmmEllipsoidConfig();
            config.targetAccelerationMax = 0;
            cfg = nrmmContinuousDesign(config);
            state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;0], ...
                [.5;.1;.1],[0;10;1],[.04;.1;.01],cfg);
            r = cfg.flow.radar;
            frame = reading();
            frame.relativePosition(1) = 25.04;
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            expected = 1+(state.tau-1)*exp(-r.alpha*.05);
            testCase.verifyGreaterThan(expected,1);
            testCase.verifyLessThan(o.windowBudget,expected);
            testCase.verifyLessThan(o.tau,o.windowBudget);
            testCase.verifyLessThanOrEqual(o.tau,o.windowBudget*(1-abs(o.normalizedInnovation)^2)+1e-10);
            testCase.verifyEqual(next.p,o.tau*r.p,'AbsTol',1e-12);
        end

        function unresolvedSpeedPreservesAdditionalCoverage(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;0], ...
                [.5;.1;.1],[0;10;1],[.04;.1;.01],cfg);
            [~,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,reading());
            expected = 1+(state.tau-1)*exp(-cfg.flow.radar.alpha*.05);
            testCase.verifyGreaterThan(o.windowBudget,expected);
            % This zero-innovation fixture has constant estimated forcing.
            r = cfg.flow.radar;
            estimated = [25*cfg.yawRateError;cfg.accelerationError;o.schedule.bound];
            power = r.gamma+sum(r.beta.*(estimated./r.limits).^2);
            decay = exp(-r.alpha*.05);
            jump = cfg.targetAccelerationMax*sqrt(r.w(3,3));
            extra = o.windowBudget-(sqrt(o.windowBudget)-jump)^2;
            testCase.verifyLessThan(o.tau,o.windowBudget);
            testCase.verifyEqual(o.tau,decay*state.tau+(1-decay)*power/r.alpha+extra,'AbsTol',1e-7);
        end

        function bothOfflineMetricsPassThePhysicalLmi(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            testCase.verifyLessThan(max(eig(flowLmi(cfg.flow.radar))),0);
            testCase.verifyLessThan(max(eig(flowLmi(cfg.flow.ego))),0);
            testCase.verifyGreaterThan(cfg.flow.radar.epsilon,cfg.radarError);
            testCase.verifyGreaterThan(cfg.flow.ego.epsilon,cfg.positionError);
        end

        function retiredDesignFieldsAreRejectedEvenWhenSavedTogether(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            cfg.eta = .5;
            cfg.designInputs.eta = .5;
            testCase.verifyError(@() initial(cfg,1,.1),'nrmmFlow:design');
        end

        function staleSensorBoundsInvalidateDesign(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            cfg.positionError = 0.1;
            testCase.verifyError(@() initial(cfg,1,.1),'nrmmFlow:design');
        end

        function singleDriftDesignCannotAdmitScheduledDynamics(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            cfg.flow.radar = rmfield(cfg.flow.radar,'omegaMax');
            testCase.verifyError(@() initial(cfg,1,.1),'nrmmFlow:design');
        end

        function unexcitedHeadingUsesFullCircleWithoutCue(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            q = exp(1i*(pi-.002));
            state = initial(cfg,q,.01);
            frame = reading();
            frame.yawRate = .1;
            frame.relativePosition = 25*[cos(.005);-sin(.005)];
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            testCase.verifyEqual(o.headingChord,2);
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
            testCase.verifyEqual(o.egoTau,next.sPsi+2*abs(next.cPsi));
            testCase.verifyEqual(o.heading,1,'AbsTol',1e-12);
            testCase.verifyLessThan(o.headingChord,.15);
            radius = sqrt(next.translationScale*next.cfg.flow.ego.p(2,2));
            testCase.verifyEqual(o.rv,radius+10*o.headingChord,'AbsTol',1e-10);
            testCase.verifyEqual(o.v,10,'AbsTol',1e-10);
        end

        function straightTireFeedbackMatchesJointBudgetIntegral(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = initial(cfg,0,1);
            % Keep the independent translation bound constant so that
            % the tire chord and its injection weight are constant.
            state.translationScale = 1;
            frame = reading();
            frame.tire = validTire();
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            e = cfg.flow.ego;
            decay = exp(-e.alpha*cfg.sampleTime);
            d = o.headingChord;
            k = e.alpha*(1-d^2);
            strength = k*(1-decay^2)/(2*e.alpha);
            omega = e.gamma+e.beta(2)*(cfg.accelerationError/e.limits(2))^2;
            dr = 2*(hypot(e.alpha,cfg.yawRateError)-e.alpha);
            bound = state.egoTau*decay+(omega+k*d^2)*(1-decay)/e.alpha ...
                +dr*k*(1-decay)^2/(2*e.alpha^2);
            testCase.verifyGreaterThan(strength,0);
            testCase.verifyEqual(next.cPsi,strength,'AbsTol',1e-9);
            testCase.verifyEqual(next.sPsi,bound-2*strength,'AbsTol',1e-9);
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

        function gnssPreparationCoversUnknownHeadingAndSpeed(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            frame = reading();
            frame.startTime = -.95;
            frame.startPosition = [-7;1];
            frame.durations = [.4 .6];
            frame.acceleration = [1 1;2 2];
            frame.yawRate = [.3 .3];
            state = onlineNrmmTrackingRuntime("ellipsoidPrepare",frame,[0;0],[.1;.1],cfg);
            expected = integral(@(t) t.*exp(-.3i*(1-t))*(1+2i),0,1);
            testCase.verifyEqual(state.u,[0;expected],'AbsTol',1e-12);
            testCase.verifyEqual(state.headingRadius,2);
            testCase.verifyEqual(state.zE(2),7.5-1i);
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            velocities = exp(-1i*linspace(0,2*pi,301))*state.zE(2)+expected;
            testCase.verifyLessThanOrEqual(max(abs(velocities-o.v)),o.rv);
            frame.startTime = frame.time-10*cfg.flow.ego.initialMomentLimit;
            frame.durations = frame.time-frame.startTime;
            frame.acceleration = [1;0];
            frame.yawRate = 0;
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidPrepare", ...
                frame,[0;0],[.1;.1],cfg),'nrmmFlow:channel');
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
            testCase.verifyLessThan(storage,min(o.egoTau,o.egoBound));
            testCase.verifyLessThanOrEqual(abs(o.v-10.1),o.rv);
        end

        function turningWindowMatchesIndependentQuadrature(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            r = cfg.flow.radar;
            g = -.12+.31i;
            [gram,s0] = nrmmContinuousObserver.innovationWindow(r,g);
            a = [0 1 0;0 0 1;0 0 g];
            kernel = @(t) exp(r.alpha*t/2)*expm(a*t)*r.gain/sqrt(r.chi);
            direct = integral(@(t) kernel(t)*kernel(t)',0,r.duration,'ArrayValued',true);
            testCase.verifyEqual(gram,direct,'AbsTol',1e-10);
            testCase.verifyEqual(s0,sqrt(real(r.reference*direct*r.reference')),'AbsTol',1e-11);
            testCase.verifyError(@() nrmmContinuousObserver.innovationWindow(r,4i*r.omegaMax), ...
                'nrmmFlow:generator');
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
                'steps',1,'parameterRadius',zeros(4,1),'normal',[0;1], ...
                'terminalDomain',[-.2 .2;8 12;-1 1;-1 1],'directionalHandoff',[8 4 40 0 .21]);
            prior = struct('contract',contract,'s',5,'a',0,'b',10,'q',1, ...
                'rs',.001,'ra',.001,'rb',.001,'rq',.001);
            frame = reading();
            frame.relativePosition = [0;25];
            frame.radarAvailable = true;
            block = struct('kind',"jointSensorBlock-v1",'time',frame.time, ...
                'heldInput',zeros(2,1),'samples',frame,'ellipsoidPrior',prior);
            [~,~,info,next] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(info.source,"fresh");
            testCase.verifyTrue(next.storedPlan.terminal.valid);
            testCase.verifyEqual(next.observer.cfg.flow,contract.observer.flow);
            testCase.verifyEqual(next.observer.cPsi,0);
        end

        function legacyDesignFieldsCannotActivateAnObserver(testCase)
            for key = ["nonlinear","allowStop","innovationFloor","transitionSteps","eta"]
                cfg = nrmmEllipsoidConfig();
                cfg.(key) = 1;
                testCase.verifyError(@() nrmmContinuousDesign(cfg),'nrmmFlow:design');
            end
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidBudget"),'nrmmEllipsoid:action');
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
