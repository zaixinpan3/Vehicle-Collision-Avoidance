classdef nrmmEllipsoidObserverTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["config","estimator","controller"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
        end
    end

    methods (Test)
        function projectionRetainsSignedCrossTerms(testCase)
            state = localPrior();
            state.p = [4 -1 0.3;-1 2 -0.2;0.3 -0.2 1];
            tube = predictiveSafetyGeometry.ellipsoidForecast(state,[0 1]);
            l = [1 1 0.5];
            testCase.verifyEqual(tube.observerRadius,[2 sqrt(l*state.p*l.')],'AbsTol',1e-13);
            testCase.verifyLessThan(tube.observerRadius(2),l*sqrt(diag(state.p)));
        end

        function headingNormalizationDoesNotAlterInternalState(testCase)
            state = localPrior();
            state.z(3) = 0;
            state.pe(3,3) = 1;
            out = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            testCase.verifyEqual(out.headingChord,2);
            testCase.verifyEqual(state.z(3),0);
            testCase.verifyFalse(out.resolved);
            testCase.verifyTrue(isnan(out.curvature));
        end

        function ratioRecoversTurningMotion(testCase)
            state = localPrior();
            state.x(3) = 1+2i;
            out = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            testCase.verifyTrue(out.resolved);
            testCase.verifyEqual(out.tangential,1,'AbsTol',1e-12);
            testCase.verifyEqual(out.curvature,0.02,'AbsTol',1e-12);
        end

        function zeroInnovationPreservesAnExactCenter(testCase)
            state = localPrior();
            [next,out] = onlineNrmmTrackingRuntime("ellipsoidStep",state,localFrame());
            testCase.verifyEqual(next.x,state.x,'AbsTol',1e-14);
            testCase.verifyEqual(next.z,[1;10;1],'AbsTol',1e-14);
            testCase.verifyEqual(out.innovationRatios,[0;0],'AbsTol',1e-14);
            testCase.verifyGreaterThan(min(eig(next.p)),0);
            testCase.verifyGreaterThan(min(eig(next.pe)),0);
        end

        function radarContradictionCannotBecomeZeroRadius(testCase)
            frame = localFrame();
            frame.relativePosition(1) = 100;
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidStep",localPrior(),frame), ...
                'nrmmEllipsoid:innovation');
        end

        function rejectsIncompleteImuInterval(testCase)
            frame = localFrame();
            frame.durations = [0.01 0.01];
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidStep",localPrior(),frame), ...
                'nrmmEllipsoid:interval');
        end

        function oneNormalMustCoverBothEndpoints(testCase)
            [density,gap] = predictiveSafetyGeometry.ellipsoidSegment([6 -6],[0.1 0.1], ...
                zeros(2),zeros(2),repmat([2;1;0;0],1,2),[2;0],1,4,1);
            testCase.verifyEqual(gap,[1.9 -10.1],'AbsTol',1e-12);
            testCase.verifyEqual(density,[0 11.6],'AbsTol',1e-12);
        end

        function separationCanIncreaseAreaOnlyOnEntry(testCase)
            cfg = collisionAvoidanceControllerConfig(struct('outputFeedback',struct('clearanceMeters',1)));
            old = struct('inputs',zeros(2,2),'density',[0 1.1;0 0]);
            fresh = struct('inputs',zeros(2,2),'density',[0 0.8;0.8 0]);
            testCase.verifyTrue(predictiveSafetyGeometry.ellipsoidBetter(fresh,old,zeros(2),cfg));
            testCase.verifyFalse(predictiveSafetyGeometry.ellipsoidBetter(old,fresh,zeros(2),cfg));
        end

        function suffixPreservesOriginalWitnessAndUsesNeutralTail(testCase)
            cfg = collisionAvoidanceControllerConfig();
            plan = struct('inputs',[0 0;0.1 0.2],'density',[0 1;0 0], ...
                'first',1,'normals',eye(2),'terminal',struct('input',zeros(2,1)));
            suffix = predictiveSafetyGeometry.ellipsoidSuffix(plan);
            testCase.verifyEqual(suffix.normals,plan.normals);
            testCase.verifyEqual(suffix.first,2);
            testCase.verifyEqual(suffix.terminal,plan.terminal);
            testCase.verifyEqual(suffix.density,[0 0]);
            fresh = struct('inputs',[0 0;0.2 0.3],'density',zeros(2));
            testCase.verifyTrue(predictiveSafetyGeometry.ellipsoidBetter(fresh,suffix,fresh.inputs,cfg));
        end

        function incompatibleHandoffContractFailsBeforeSearch(testCase)
            cfg = collisionAvoidanceControllerConfig();
            frame = localFrame();
            frame.yawRate = 0;
            frame.acceleration = zeros(2,1);
            frame.radarAvailable = true;
            block = struct('time',frame.time,'samples',frame,'heldInput',[0;0], ...
                'kind',"jointSensorBlock-v1");
            block.ellipsoidPrior.contract = struct('steps',1,'parameterRadius',zeros(4,1), ...
                'normal',[0;0],'terminalDomain',zeros(4,2),'egoSupport',1);
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:contract');
        end

        function contractionUsesJointShapeAndAbsorbingJump(testCase)
            [plan,c,shapes,cfg] = localPolicyFixture();
            state = plan.root;
            state.x(2) = -10;
            state.p = [0.04 -0.01 0;-0.01 0.02 0;0 0 0.02];
            law = terminalSafeSet.directionalLaw(state,c,shapes,cfg);
            out = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            point = terminalSafeSet.directionalSummary(state,0,[0;0],law);
            h = cfg.controller.sampleTime;
            row = [0.5 0.5+h h+h^2/2];
            expected = (1-out.headingChord)*(row*state.x)-sqrt(row*state.p*row.') ...
                -law.jerkLoss-state.cfg.targetAccelerationMax*row(3)-0.5*law.threshold;
            testCase.verifyEqual(point(3),expected,'AbsTol',1e-12);
        end

        function validHoldAloneCannotEstablishClosure(testCase)
            [plan,c,shapes,cfg] = localPolicyFixture();
            c.feedback.enclose = @(ctx,j) localPolicyImage(ctx,j,1);
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.verifyFalse(proof.valid);
            testCase.verifyNotEmpty(proof.images{1});
        end

        function feedbackFollowsTheObservedCellAndRetainsItsAxis(testCase)
            [plan,c,shapes,cfg] = localPolicyFixture();
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.assertTrue(proof.valid);
            [first,proof] = terminalSafeSet.feedbackCommand(proof,plan.root,0,[0;0]);
            testCase.verifyEqual(first,c.feedback.actions(:,1));
            next = plan.root;
            next.x(1) = 35;
            [second,proof] = terminalSafeSet.feedbackCommand(proof,next,0,first);
            testCase.verifyEqual(second,c.feedback.actions(:,2));
            next.z(3) = 1i;
            testCase.verifyError(@() terminalSafeSet.feedbackCommand(proof,next,0,second), ...
                'ellipsoidPcbf:outsidePolicy');
        end

        function exhaustedPrefixUsesCurrentReadingWithoutSolving(testCase)
            [plan,c,shapes,cfg] = localPolicyFixture();
            plan.root.cfg.yawRateError = 0;
            plan.root.cfg.accelerationError = 0;
            plan.root.x(1) = 35;
            plan.first = 1;
            plan.originalInputs = plan.inputs;
            plan.density = [0 0];
            plan.terminal = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.assertTrue(plan.terminal.valid);
            previous = struct('kind',"ellipsoidPcbf-v1",'configuration',cfg,'contract',c, ...
                'observer',plan.root,'storedPlan',plan,'appliedInput',[0;0],'reference',[]);
            h = cfg.controller.sampleTime;
            fix = struct('time',h,'position',[10*h;0],'relativePosition',[35;0], ...
                'yawRate',0,'acceleration',zeros(2,1),'radarAvailable',true);
            block = struct('time',h,'samples',fix,'heldInput',[0;0],'kind',"jointSensorBlock-v1");
            [command,~,prediction,state] = collisionAvoidanceController(block,[],[],cfg,previous);
            testCase.verifyEqual(prediction.source,"terminalFeedback");
            testCase.verifyEqual(command,c.feedback.actions(:,2));
            testCase.verifyEqual(state.pcbfValue,0);
            testCase.verifyEmpty(state.storedPlan.inputs);
        end

        function rejectsInfeasibleDirectionalMomentAndShortLookahead(testCase)
            [plan,c,shapes,cfg] = localPolicyFixture();
            c.feedback.cells(3,1,1) = -20;
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.verifyFalse(proof.valid);
            c.feedback.lambda = cfg.controller.sampleTime/2;
            testCase.verifyError(@() terminalSafeSet.directionalLaw(plan.root,c,shapes,cfg), ...
                'MATLAB:notGreaterEqual');
        end

        function cannotAdmitAnUncoveredOrUnexecutablePolicy(testCase)
            [plan,c,shapes,cfg] = localPolicyFixture();
            unknown = c;
            unknown.feedback.enclose = @(ctx,j) [];
            proof = terminalSafeSet.feedbackHandoff(plan,unknown,shapes,cfg);
            testCase.verifyFalse(proof.valid);
            wide = c;
            wide.feedback.cells(6,2,1) = 20;
            proof = terminalSafeSet.feedbackHandoff(plan,wide,shapes,cfg);
            testCase.verifyFalse(proof.valid);
            cfg.model.brakingRatioRateMaximum = 0.01;
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.verifyFalse(proof.valid);
        end

        function positiveGapCannotReplaceTerminalDomain(testCase)
            state = localPrior();
            state.cfg.curvatureMax = 0;
            tube = predictiveSafetyGeometry.ellipsoidForecast(state,[0 1]);
            contract = struct('normal',[1;0],'egoSupport',5, ...
                'terminalDomain',[-1 1;0 9;-1 1;-1 1]);
            proof = terminalSafeSet.ellipsoidHandoff(nrmmSet([0;0;0;10;0;0]),tube, ...
                30,0.1,repmat([2;1;0;0],1,2),contract,collisionAvoidanceControllerConfig());
            testCase.verifyGreaterThan(proof.gap,0);
            testCase.verifyFalse(proof.valid);
        end
    end
end

function state = localPrior()
    cfg = nrmmEllipsoidConfig();
    state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;0], ...
        [0.1;0.1;0.1],[0;10;1],[0.03;0.1;0.01],cfg);
end

function frame = localFrame()
    frame = struct('time',0.1,'durations',[0.04 0.06],'position',[1;0], ...
        'relativePosition',[25;0],'acceleration',zeros(2),'yawRate',[0 0]);
end

function [plan,c,shapes,cfg] = localPolicyFixture()
    % Synthetic interface boxes for unit tests only. They make no claim
    % about reachable observer histories for a physical encounter.
    cfg = collisionAvoidanceControllerConfig();
    plan.root = localPrior();
    plan.root.pe = 1e-10*eye(3);
    plan.entries = {nrmmSet([0;0;0;10;0;0])};
    plan.inputs = zeros(2,1);
    shapes = repmat([2;1;0;0],1,2);
    c.normal = [1;0];
    c.terminalDomain = [-1 1;0 15;-1 1;-1 1];
    c.parameterRadius = zeros(4,1);
    f.lambda = 1;
    f.eta = 0.5;
    f.accelerationBound = 25;
    f.actions = [0 0;0 0.01];
    f.cells = [20 30;20 40;1 25;10 10;0 0;0 0.0002;0 0;1 1;0 0;0 0.02;0 0;0 0.01];
    f.cells(:,:,2) = f.cells;
    f.cells(1,:,2) = [30 40];
    f.enclose = @(ctx,j) localPolicyImage(ctx,j,0);
    c.feedback = f;
end

function boxes = localPolicyImage(ctx,j,overflow)
    boxes = ctx.law.cells;
    boxes(11:12,:,:) = repmat(ctx.law.actions(:,max(1,j)),1,2,2);
    boxes(1,2,2) = boxes(1,2,2)+overflow*(j>0);
end
