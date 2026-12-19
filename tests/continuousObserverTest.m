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
        function designReportsWorstClearanceSupport(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            r = cfg.flow.radar;
            rows = [1 0 0;1 1 0;1 1.1 .1025];
            testCase.verifyEqual(r.rows,rows,'AbsTol',1e-14);
            testCase.verifyEqual(r.rowRadius,sqrt(max(diag(rows*r.p*rows'))),'AbsTol',1e-12);
            testCase.verifyEqual(r.gain,r.chi*r.p(:,1),'AbsTol',1e-12);
            testCase.verifyEqual(sum(r.beta)+r.gamma,r.alpha,'AbsTol',1e-12);
        end

        function fixedForecastUsesWholeHoldJerk(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = initial(cfg,1,.01);
            t = cfg.sampleTime;
            tube = predictiveSafetyGeometry.ellipsoidForecast(state,t);
            row = [1 t t^2/2];
            testCase.verifyEqual(tube.center,row*state.x,'AbsTol',1e-12);
            testCase.verifyEqual(tube.radius,sqrt(row*state.p*row')+cfg.flow.jerk*t^3/6,'AbsTol',1e-12);
        end

        function branchCoverageIncludesTheSignedFloor(testCase)
            cellBox = zeros(13,2);
            cellBox(13,:) = [2 4];
            image.box = cellBox;
            testCase.verifyTrue(terminalSafeSet.layerCovered(image,[0;0],cellBox,[-1 1],true,0));
            image.box(13,1) = 1;
            image.rows = repmat([100 0 0 0],3,1);
            testCase.verifyFalse(terminalSafeSet.layerCovered(image,[0;0],cellBox,[-1 1],true,0));
        end

        function signedCellChecksEntryAndMomentAtSameThreshold(testCase)
            cfg = collisionAvoidanceControllerConfig();
            sensors = nrmmContinuousDesign(nrmmEllipsoidConfig());
            observer = initial(sensors,1,.01);
            f = struct('lambda',1,'eta',.5,'accelerationBound',25, ...
                'actions',[0;0],'enclose',@(~,~) []);
            f.cells = [20 30;20 40;1 25;10 10;0 0;0 .0002;0 0;1 1;0 0;0 .02;0 0;0 0;3 4];
            contract = struct('normal',[1;0],'feedback',f);
            law = terminalSafeSet.directionalLaw(observer,contract,repmat([2;1;0;0],1,2),cfg);
            law.cells(2,1) = law.distance+.01;
            law.cells(3,1) = -.1;
            [valid,loss] = terminalSafeSet.feedbackHold(law,1,sensors,zeros(4,1),cfg);
            testCase.verifyTrue(valid);
            testCase.verifyEqual(loss,0);
            law.cells(13,1) = -law.targetBound;
            [valid,loss] = terminalSafeSet.feedbackHold(law,1,sensors,zeros(4,1),cfg);
            testCase.verifyFalse(valid);
            testCase.verifyGreaterThan(loss,0);
        end

        function retainedHistorySharpensOnlyThePhysicalRow(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;0], ...
                1e-5*ones(3,1),[0;10;1],1e-5*ones(3,1),cfg);
            frame = reading();
            frame.relativePosition(1) = 25.04;
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            r = cfg.flow.radar;
            testCase.verifyEqual(next.p,r.p);
            testCase.verifyEqual(o.freeCenter,[25;0;0],'AbsTol',1e-12);
            x = real(o.normalizedInnovation);
            testCase.verifyEqual(x,real(r.reference*(next.x-o.freeCenter))/r.s0,'AbsTol',1e-12);
            law = struct('normal',1,'resetBodyAxis',true,'h',.05,'lambda',1, ...
                'eta',.5,'moment',.05125,'threshold',0,'targetBound',cfg.flow.lc, ...
                'jerkLoss',cfg.flow.jerk*(.05^2/2+.05^3/6),'rows',diag([1 1 .5])*r.rows);
            fresh = terminalSafeSet.directionalSummary(next,0,[0;0],law);
            branch = terminalSafeSet.directionalSummary(next,0,[0;0],law,true);
            row = law.rows(3,:);
            radius = sqrt(row*next.p*row');
            jump = cfg.targetAccelerationMax*law.moment*(o.speedLower<=cfg.targetAccelerationMax*law.h);
            testCase.verifyEqual(fresh(3),real(row*next.x)-radius-law.jerkLoss-jump,'AbsTol',1e-10);
            testCase.verifyEqual(branch(3)-fresh(3),radius*(1-sqrt(1-x^2)),'AbsTol',1e-10);
            testCase.verifyGreaterThan(branch(3),fresh(3));
        end

        function rankedDispatchCarriesObservedProjection(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            frame = reading();
            frame.relativePosition(2) = .04;
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",initial(cfg,1,.01),frame);
            law = struct('normal',1i,'resetBodyAxis',true,'h',.05,'lambda',1, ...
                'eta',.5,'moment',.05125,'threshold',0,'targetBound',cfg.flow.lc, ...
                'jerkLoss',cfg.flow.jerk*(.05^2/2+.05^3/6),'continuous',true, ...
                'actions',[0;-.2],'rows',diag([1 1 .5])*cfg.flow.radar.rows);
            point = terminalSafeSet.directionalSummary(next,0,[0;0],law,true);
            law.cells = [point point];
            proof = struct('law',law,'valid',true,'rank',1,'lastCell',0,'windows',[0 1]);
            proof.images = {struct('box',law.cells)};
            proof.leaves = {[]};
            [command,chosen] = terminalSafeSet.feedbackCommand(proof,next,0,[0;0]);
            testCase.verifyEqual(command,law.actions);
            testCase.verifyEqual(chosen.witness.x,imag(o.normalizedInnovation));
            testCase.verifyEqual(chosen.witness.lower,point(1:3));
            proof.windows = [-1 0];
            testCase.verifyError(@() terminalSafeSet.feedbackCommand(proof,next,0,[0;0]), ...
                'ellipsoidPcbf:outsidePolicy');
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

        function oversizedPriorUsesElapsedTimeOnly(testCase)
            cfg = nrmmContinuousDesign(nrmmEllipsoidConfig());
            state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;0], ...
                [.5;.1;.1],[0;10;1],[.04;.1;.01],cfg);
            r = cfg.flow.radar;
            [next,o] = onlineNrmmTrackingRuntime("ellipsoidStep",state,reading());
            expected = 1+(state.initialRadar-1)*exp(-r.alpha*.05);
            testCase.verifyGreaterThan(expected,1);
            testCase.verifyEqual(next.p,expected*r.p,'AbsTol',1e-12);
            testCase.verifyFalse(any(isfield(o,{'tau','egoTau','parameterBox','headingArc'})));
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
            testCase.verifyEqual(next.cPsi,0);
            testCase.verifyEqual(o.heading,1,'AbsTol',1e-12);
            testCase.verifyLessThan(o.headingChord,.15);
            radius = sqrt(next.translationBound*next.cfg.flow.ego.p(2,2));
            testCase.verifyEqual(o.rv,radius+10*o.headingChord,'AbsTol',1e-10);
            testCase.verifyEqual(o.v,10,'AbsTol',1e-10);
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
            testCase.verifyLessThan(storage,o.egoBound);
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
                cfg.flow.radar,.05,1,rows,zeros(3,1),o.supportFactor);
            x = real(o.normalizedInnovation);
            envelope = bounds(:,1)+bounds(:,2)*x-bounds(:,4)*sqrt(1-x^2);
            actual = rows*[25;0;0];
            testCase.verifyEqual(bounds(3,4),sqrt(rows(3,:)*next.p*rows(3,:)'),'AbsTol',1e-10);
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
            testCase.verifyLessThan(next.observer.headingRadius,.2);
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
