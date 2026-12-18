classdef nrmmEllipsoidObserverTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["src/config","src/estimator","src/controller"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
        end
    end

    methods (Test)
        function offlineChannelsAndTerminalInclusion(testCase)
            state = localPrior();
            table = state.cfg.radar;
            testCase.verifySize(table.weights,[1 6]);
            testCase.verifyGreaterThan(min(table.weights),0);
            testCase.verifyEqual(sum(table.weights),1,'AbsTol',1e-14);
            testCase.verifyLessThanOrEqual(max(eig(table.phase(end).pi,table.invariant)),1);
            testCase.verifyLessThanOrEqual(max(eig(table.phase(end-1).pi,table.invariant)),1);
            testCase.verifySize(state.cfg.gnss.invariant,[2 2]);
        end

        function physicalMomentsReproduceSteadyDesign(testCase)
            c = nrmmEllipsoidConfig(.25);
            c.lambda = .25;
            c.radarError = .01757;
            c.rangeMax = 10;
            c.relativeSpeedMax = 15;
            c.targetAccelerationMax = 0;
            c.targetSpeedMax = 10;
            c.curvatureMax = sqrt(.001);
            c.transitionSteps = 30;
            c = nrmmInvariantDesign(c,[c.radarError;.8;.001],[.04;.1;.01],[.4 .5124]);
            r = c.radar;
            h = c.sampleTime;
            t = [1 h h^2/2;0 1 h;0 0 1];
            b3 = 1+c.yawRateError*sqrt(10);
            q1 = diag([(.02*h)^2 0 0]);
            q2 = .06^2*[h^4/3 h^3/2 0;h^3/2 h^2 0;0 0 0];
            q3 = b3^2*[h^6/20 h^5/8 h^4/6;h^5/8 h^4/3 h^3/2;h^4/6 h^3/2 h^2];
            w = r.weights;
            m = t*r.invariant*t.'/w(1)+q1/w(2)+q2/w(3)+q3/w(4);
            s = m(1,1)+c.radarError^2/w(5);
            rows = [1 0 0;1 h 0;1 3*h 3*h^2];
            testCase.verifyEqual(r.phase(end).m,m,'AbsTol',1e-11);
            testCase.verifyEqual(r.phase(end).gain,m(:,1)/s,'AbsTol',1e-11);
            testCase.verifyEqual(r.directionRadii,sqrt(diag(rows*r.invariant*rows.')),'AbsTol',1e-12);
            testCase.verifyLessThan(max(r.directionRadii),.42);
        end

        function fixedGainMatchesUnforcedInformationEquation(testCase)
            c = nrmmEllipsoidConfig(.25);
            c.yawRateError = 0;
            c.accelerationError = 0;
            c.targetAccelerationMax = 0;
            c.curvatureMax = 0;
            c.imuAccelerationMax = 0;
            c.transitionSteps = 0;
            c = nrmmInvariantDesign(c,1e-5*ones(3,1),1e-5*ones(3,1));
            expected = c.radarError^2*[1.75 4.5 4;4.5 33 40;4 40 64];
            testCase.verifyEqual(c.radar.invariant,expected,'AbsTol',1e-8);
            testCase.verifyEqual(c.radar.phase.gain,[.875;2.25;2],'AbsTol',1e-7);
        end

        function staleBoundsCannotReuseTheOfflineTable(testCase)
            state = localPrior();
            c = state.cfg;
            c.radarError = 2*c.radarError;
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidInitialize",0, ...
                state.x,[.1;.1;.1],state.z,[.03;.1;.01],c),'nrmmEllipsoid:design');
        end

        function missingChannelLimitsRequireOfflineRegeneration(testCase)
            state = localPrior();
            c = state.cfg;
            c.radar = rmfield(c.radar,'channelBounds');
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidInitialize",0, ...
                state.x,[.1;.1;.1],state.z,[.03;.1;.01],c),'nrmmEllipsoid:design');
        end

        function unforcedTransitionPreservesInitialVelocityInformation(testCase)
            c = nrmmEllipsoidConfig(0.25);
            c.radarError = 0.01812;
            c.accelerationError = 0;
            c.yawRateError = 0;
            c.targetAccelerationMax = 0;
            c.curvatureMax = 0;
            c.imuAccelerationMax = 0;
            c = nrmmInvariantDesign(c,[c.radarError;.8;.001],[.04;.1;.01]);
            testCase.verifyEqual(c.radar.weights,[.5 .5]);
            testCase.verifyEqual(sqrt(c.radar.phase(1).pi(2,2)),.203891924864,'AbsTol',1e-10);
            testCase.verifyLessThan(c.radar.inflation,1.05);
            testCase.verifyGreaterThan(c.radar.inflation,1);
        end

        function localScaleUsesCompletedHoldBoundsForBothSensors(testCase)
            state = localPrior();
            [~,out] = onlineNrmmTrackingRuntime("ellipsoidStep",state,localFrame());
            cfg = state.cfg;
            h = cfg.sampleTime;
            er = cfg.yawRateError;
            ea = cfg.accelerationError;
            lc = hypot(cfg.targetAccelerationMax,cfg.curvatureMax*cfg.targetSpeedMax^2);
            speed = sqrt(state.p(2,2));
            d = 25+sqrt(state.p(1,1))+h*speed+h^2*(lc+ea)/2;
            u = speed+h*(lc+ea);
            ratios = [d/cfg.rangeMax (ea+er*u)/(ea+er*cfg.relativeSpeedMax) ...
                (out.jerkErrorBound+er*lc)/(cfg.radar.jerkBound+er*lc) 0];
            wr = cfg.radar.weights;
            we = cfg.gnss.weights;
            testCase.verifyEqual(out.radarRatios,ratios,'AbsTol',1e-13);
            testCase.verifyEqual(out.tau,wr*[1 ratios.^2 1].','AbsTol',1e-13);
            testCase.verifyLessThan(out.tau,1-wr(5));
            testCase.verifyEqual(out.egoTau,we*[1;(ea/(ea+40))^2;1],'AbsTol',1e-13);
        end

        function firstTransitionRescalesProcessAndSensorWeightsTogether(testCase)
            c = nrmmEllipsoidConfig();
            c.radarInitialAlpha = .63;
            c = nrmmInvariantDesign(c,[.1;.1;.1],[.03;.1;.01],.5);
            table = c.radar;
            bounds = .5*table.channelBounds;
            bounds(end) = 0;
            budget = onlineNrmmTrackingRuntime("ellipsoidBudget",table,1,.3,bounds);
            expected = .63*.3+.37/.5*(.25*sum(table.weights(2:4))+table.weights(end));
            testCase.verifyEqual(budget,expected,'AbsTol',1e-13);
            testCase.verifyEqual(table.phase(2).weights,table.weights);
        end

        function possibleStopRetainsJumpWeight(testCase)
            state = localPrior();
            state.x(2) = -10;
            frame = localFrame();
            frame.relativePosition(1) = 24.5;
            [~,out] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            testCase.verifyTrue(out.stopCovered);
            testCase.verifyEqual(out.radarRatios(4),1);
            testCase.verifyFalse(out.nonlinearUsed);
        end

        function noProcessChannelsStillChargeMeasurement(testCase)
            [plan,~,~,~] = localPolicyFixture();
            table = plan.root.cfg.gnss;
            [budget,ratios] = onlineNrmmTrackingRuntime("ellipsoidBudget",table,1,.2,0);
            testCase.verifyEmpty(ratios);
            testCase.verifyEqual(budget,.6,'AbsTol',1e-14);
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidBudget",table,1,.2,eps), ...
                'nrmmEllipsoid:domain');
        end

        function fullProcessBudgetRecoversUniformBound(testCase)
            state = localPrior();
            table = state.cfg.radar;
            budget = onlineNrmmTrackingRuntime("ellipsoidBudget",table,1,.3,table.channelBounds);
            testCase.verifyEqual(budget,1-.7*table.weights(1),'AbsTol',1e-14);
        end

        function localBudgetRejectsGloballyPlausibleInnovation(testCase)
            state = localPrior();
            frame = localFrame();
            [~,out] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            frame.relativePosition(2) = sqrt(state.cfg.radar.phase(1).s*(1+out.priorScales(1))/2);
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidStep",state,frame), ...
                'nrmmEllipsoid:innovation');
        end

        function uncertainPriorScaleEnclosesEitherSlopeSign(testCase)
            state = localPrior();
            step = state.cfg.radar.phase(1);
            rows = terminalSafeSet.innovationRows(state.x,step.m,step.noise,1, ...
                [1 0 0;-1 0 0],[0;0],[.25 1],.01);
            a = step.gain(1)*sqrt(step.s);
            testCase.verifyEqual(rows(:,2:3),[.5*a a;-a -.5*a],'AbsTol',1e-13);
            testCase.verifyEqual(rows(:,4),sqrt(step.pi(1,1))*ones(2,1),'AbsTol',1e-13);
        end

        function nonunitBudgetControlsGainProjectionAndFloor(testCase)
            state = localPrior();
            state.tau = .5;
            state.headingRadius = 2;
            state.phase = numel(state.cfg.radar.phase);
            step = state.cfg.radar.phase(end);
            frame = localFrame();
            [~,prior] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            budget = prior.priorScales(1);
            frame.relativePosition(2) = sqrt(step.s*budget)*.999;
            [next,out] = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
            [rows,~] = terminalSafeSet.innovationRows(state.x,step.m,step.noise,1i, ...
                [0 1 0],0,budget,state.cfg.innovationFloor);
            testCase.verifyEqual(out.normalizedInnovation,.999i,'AbsTol',1e-13);
            testCase.verifyEqual(out.tau,budget*state.cfg.innovationFloor,'AbsTol',1e-14);
            testCase.verifyEqual(next.phase,state.phase);
            testCase.verifyEqual(next.p,out.tau*step.pi,'AbsTol',1e-14);
            testCase.verifyEqual(imag(next.x(2))-out.rx(2), ...
                rows(2)*.999-rows(4)*sqrt(state.cfg.innovationFloor),'AbsTol',1e-12);
        end

        function rejectsContradictionBeforeApplyingFloor(testCase)
            state = localPrior();
            state.tau = .1;
            frame = localFrame();
            frame.relativePosition(2) = .9*sqrt(state.cfg.radar.phase(1).s);
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidStep",state,frame), ...
                'nrmmEllipsoid:innovation');
        end

        function zeroExcitationLeavesGyroUncertainty(testCase)
            state = localPrior();
            [~,out] = onlineNrmmTrackingRuntime("ellipsoidStep",state,localFrame());
            testCase.verifyEqual(out.headingChord,state.headingRadius+.05*state.cfg.yawRateError,'AbsTol',1e-14);
            testCase.verifyEqual(out.nextPhase,2);
        end

        function rejectsWrongPeriodBeforeUsingScheduledGain(testCase)
            frame = localFrame();
            frame.time = .1;
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidStep",localPrior(),frame), ...
                'nrmmEllipsoid:period');
        end

        function rejectsOutsideDesignRange(testCase)
            state = localPrior();
            state.x(1) = state.cfg.rangeMax;
            testCase.verifyError(@() onlineNrmmTrackingRuntime("ellipsoidStep",state,localFrame()), ...
                'nrmmEllipsoid:domain');
        end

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
            state.headingRadius = 1;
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
            testCase.verifyEqual(next.z,[0.5;10;1],'AbsTol',1e-14);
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

        function bodyAxisRemovesOnlyTheAbsoluteHeadingPenalty(testCase)
            [plan,c,shapes,cfg] = localPolicyFixture();
            state = plan.root;
            state.headingRadius = 1.2;
            fixed = terminalSafeSet.directionalLaw(state,c,shapes,cfg);
            c.feedback.resetBodyAxis = true;
            reset = terminalSafeSet.directionalLaw(state,c,shapes,cfg);
            old = terminalSafeSet.directionalSummary(state,0,[0;0],fixed);
            point = terminalSafeSet.directionalSummary(state,0,[0;0],reset);
            testCase.verifyLessThan(old(1),0);
            testCase.verifyEqual(point(1),25-sqrt(state.p(1,1)),'AbsTol',1e-13);
            testCase.verifyEqual(point(10),0);
            testCase.verifyEqual(point(6),old(6));
            testCase.verifyGreaterThan(point(6),12);
        end

        function resetAxisRequiresNewEntryAfterRotation(testCase)
            [plan,c,shapes,cfg] = localPolicyFixture();
            c.feedback.resetBodyAxis = true;
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.assertTrue(proof.valid);
            rotated = plan.root;
            rotated.z(2:3) = 1i*rotated.z(2:3);
            [u,proof] = terminalSafeSet.feedbackCommand(proof,rotated,0,[0;0]);
            testCase.verifyEqual(u,[0;0]);
            rotated.x(1) = -25i;
            testCase.verifyError(@() terminalSafeSet.feedbackCommand(proof,rotated,0,u), ...
                'ellipsoidPcbf:outsidePolicy');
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

        function radarInnovationRetainsItsDirectionForDispatch(testCase)
            frame = localFrame();
            frame.relativePosition(2) = -0.01;
            [next,out] = onlineNrmmTrackingRuntime("ellipsoidStep",localPrior(),frame);
            testCase.verifyEqual(next.normalizedInnovation,-1i*sqrt(out.innovationRatios(1)), ...
                'AbsTol',1e-14);
            testCase.verifyEqual(out.normalizedInnovation,next.normalizedInnovation);
            testCase.verifyLessThan(imag(out.normalizedInnovation),0);
        end

        function movingNeutralPlaneNeedsAnOutgoingSpeedGuarantee(testCase)
            [~,c,shapes,cfg] = localPolicyFixture();
            c.terminalDomain = [0 0;0.1 1.4;0 0;0 0];
            c.egoSupport = 3;
            c.egoSlope = 1.4;
            ego = nrmmSet([0;0;0;1;0;0]);
            tube = struct('speed',[1.4;1.5],'curvature',[0 0],'acceleration',[0 0], ...
                'yaw',0,'yawRadius',0,'course',0,'courseRadius',0);
            check = @(t) terminalSafeSet.ellipsoidHandoff(ego,t,12,0.1,shapes,c,cfg);
            witness = check(tube);
            testCase.verifyTrue(witness.valid);
            tube.courseRadius = 0.1;
            uncertain = check(tube);
            testCase.verifyFalse(uncertain.valid);
            tube.courseRadius = 0;
            tube.acceleration = [-0.1 0];
            braking = check(tube);
            testCase.verifyFalse(braking.valid);
        end

        function windowsAloneCannotCoverAnInteriorGuardFailure(testCase)
            [plan,c,shapes,cfg] = localLayers();
            c.feedback.enclose = @localGuardHole;
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.verifyEqual(proof.rank,[2 1 1]);
            testCase.verifyFalse(proof.valid);
        end

        function futureRowRetainsInnovationAndShapeDependence(testCase)
            h = 0.25;
            t = [1 h h^2/2;0 1 h;0 0 1];
            m = 6*t*diag([0.01 0.8 0.001].^2)*t.';
            rows = [0 1 0;0.5 0.375 0.09375];
            [limits,lower] = terminalSafeSet.innovationRows([10;0;0],m,0.01^2/0.5,1,rows,[0;0],1,eps);
            testCase.verifyEqual(limits(:,4),[0.11294941;0.04629364],'AbsTol',1e-8);
            testCase.verifyEqual(lower,[0;5]-sqrt(diag(rows*m*rows.')),'AbsTol',1e-13);
            testCase.verifyGreaterThan(lower(1),-abs(limits(1,2))-limits(1,4));
            coast = terminalSafeSet.innovationIntervals(limits(1,:),0,[-1 1],eps);
            brake = terminalSafeSet.innovationIntervals(limits(1,:).*[-1 -1 -1 1],-0.4,[-1 1],eps);
            switchPoint = 0.22/limits(1,2);
            testCase.verifyLessThan(coast(1,1),switchPoint);
            testCase.verifyGreaterThan(brake(end,2),switchPoint);
            testCase.verifyTrue(terminalSafeSet.coversInnovations([coast;brake]));
        end

        function intervalSolverPreservesSignsFloorsAndGaps(testCase)
            hole = terminalSafeSet.innovationIntervals([0.6 0 0 1],0,[-1 1],0);
            testCase.verifyEqual(hole,[-1 -0.8;0.8 1],'AbsTol',1e-14);
            testCase.verifyFalse(terminalSafeSet.coversInnovations(hole));
            floorCut = terminalSafeSet.innovationIntervals([0.6 0 0 1],0,[-1 1],0.5);
            testCase.verifyEmpty(floorCut);
            negative = terminalSafeSet.innovationIntervals([-2 0 0 1],0,[-1 1],0);
            testCase.verifyEmpty(negative);
            testCase.verifyFalse(terminalSafeSet.coversInnovations([-1 0;eps 1]));
            testCase.verifyTrue(terminalSafeSet.coversInnovations([-1 0;0 1]));
        end

        function complementaryInnovationsCoverWithoutACommonAction(testCase)
            plus = terminalSafeSet.innovationIntervals([0.2 1 1 0.1],0,[-1 1],eps);
            minus = terminalSafeSet.innovationIntervals([0.2 -1 -1 0.1],0,[-1 1],eps);
            testCase.verifyFalse(terminalSafeSet.coversInnovations(plus));
            testCase.verifyFalse(terminalSafeSet.coversInnovations(minus));
            testCase.verifyTrue(terminalSafeSet.coversInnovations([plus;minus]));
            uncertain = terminalSafeSet.innovationIntervals([0.2 -1 1 0.1],0,[-1 1],eps);
            testCase.verifyEqual(uncertain,[plus(1) minus(end)],'AbsTol',1e-14);
        end

        function layersReachNeutralAndUseTheMeasuredInnovation(testCase)
            [plan,c,shapes,cfg] = localLayers();
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.assertTrue(proof.valid);
            testCase.verifyEqual(proof.rank,[2 1 1]);
            state = plan.root;
            state.normalizedInnovation = 0;
            [first,proof] = terminalSafeSet.feedbackCommand(proof,state,0,[0;0]);
            state.x(1) = 35;
            state.normalizedInnovation = -0.5;
            [left,leaf] = terminalSafeSet.feedbackCommand(proof,state,0,first);
            state.normalizedInnovation = 0.5;
            right = terminalSafeSet.feedbackCommand(proof,state,0,first);
            testCase.verifyEqual(left,c.feedback.actions(:,2));
            testCase.verifyEqual(right,c.feedback.actions(:,3));
            testCase.verifyTrue(leaf.neutral.valid);
            testCase.verifyEqual(leaf.neutral.image.radius,0.1);
        end

        function incompleteLayerCannotUseCircularOrMissingEvidence(testCase)
            [plan,c,shapes,cfg] = localLayers();
            c.feedback.windows(3,1) = eps;
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.verifyFalse(proof.valid);
            c.feedback.neutral = @(ctx,j) [];
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.verifyFalse(proof.valid);
            testCase.verifyTrue(all(isinf(proof.rank)));
        end

        function neutralLeafNeedsNoFurtherRadarUpdate(testCase)
            [plan,c,shapes,cfg] = localLayers();
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            state = plan.root;
            state.x(1) = 35;
            state.normalizedInnovation = -0.5;
            proof.lastCell = 1;
            [command,plan.terminal] = terminalSafeSet.feedbackCommand(proof,state,0,[0;0]);
            plan.first = 2;
            plan.originalInputs = plan.inputs;
            plan.inputs = zeros(2,0);
            plan.density = zeros(0,2);
            previous = struct('kind',"ellipsoidPcbf-v1",'configuration',cfg,'contract',c, ...
                'observer',state,'storedPlan',plan,'appliedInput',command,'reference',[]);
            h = cfg.controller.sampleTime;
            sample = struct('time',h,'position',[0;0],'yawRate',0, ...
                'acceleration',zeros(2,1),'radarAvailable',false);
            block = struct('time',h,'samples',sample,'heldInput',command,'kind',"jointSensorBlock-v1");
            [u,~,info,next] = collisionAvoidanceController(block,[],[],cfg,previous);
            testCase.verifyEqual(u,[0;0]);
            testCase.verifyEqual(info.source,"terminalNeutral");
            block.time = 2*h;
            block = rmfield(block,'samples');
            block.heldInput = u;
            [u,~,info] = collisionAvoidanceController(block,[],[],cfg,next);
            testCase.verifyEqual(u,[0;0]);
            testCase.verifyEqual(info.pcbfValue,0);
        end

        function conditionalRadiusClosesTheVelocityGap(testCase)
            h = 0.25;
            t = [1 h h^2/2;0 1 h;0 0 1];
            radar = 0.0188;
            options = nrmmEllipsoidConfig(h);
            options.radarError = radar;
            options.radarInitialAlpha = .63;
            options.accelerationError = 0;
            options.yawRateError = 0;
            options.targetAccelerationMax = 0;
            options.curvatureMax = 0;
            options.imuAccelerationMax = 0;
            options = nrmmInvariantDesign(options,[radar;.8;.001],[.04;.1;.01]);
            table = options.radar;
            step = table.phase(1);
            b = t*table.prior*t.';
            optimum = (radar*b(1,2)+sqrt((b(1,1)-radar^2)*det(b(1:2,1:2))))/b(1,1);
            budget = onlineNrmmTrackingRuntime("ellipsoidBudget",table,1,1,zeros(1,4));
            [rows,~] = terminalSafeSet.innovationRows([10;0;0],step.m,step.noise,1, ...
                [0 1 0;0.5 0.375 0.09375],[0;0],budget,options.innovationFloor);
            v = rows(1,:);
            c = (1.4-0.45*0.9*9.81*h)/2;
            x = c/v(2);
            brake = v.*[-1 -1 -1 1];
            coastRegion = terminalSafeSet.innovationIntervals(v,0,[x 1],0.01);
            brakeRegion = terminalSafeSet.innovationIntervals(brake,-2*c+0.00072,[-1 x],0.01);
            fixed = [terminalSafeSet.innovationIntervals(v,0,[-1 1],1); ...
                terminalSafeSet.innovationIntervals(brake,-2*c,[-1 1],1)];
            testCase.verifyFalse(terminalSafeSet.coversInnovations(fixed));
            testCase.verifyTrue(terminalSafeSet.coversInnovations([brakeRegion;coastRegion]));
            testCase.verifyEqual(c-v(4)*sqrt(1-x^2),0.00072827,'AbsTol',1e-8);
            testCase.verifyGreaterThan(0.2-2*rows(2,4),0.02672);
            testCase.verifyEqual(optimum,.20403066,'AbsTol',1e-8);
            testCase.verifyGreaterThan(optimum,c);
            testCase.verifyEqual(step.weights,[.63 .37],'AbsTol',1e-14);
            testCase.verifyEqual(table.phase(2).weights,[.5 .5]);
            testCase.verifyEqual(table.inflation,1.045385,'AbsTol',1e-6);
        end

        function earlierHandoffSurvivesAndMoreHoldsCanReduceLoss(testCase)
            [plan,c,shapes,cfg] = localBranching();
            c.steps = 2;
            short = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            c.steps = 5;
            longer = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.assertTrue(short.valid && longer.valid);
            testCase.verifyEqual(short.lossByDepth(2),0.08,'AbsTol',1e-12);
            testCase.verifyEqual(longer.lossByDepth(1:2),short.lossByDepth);
            testCase.verifyEqual(longer.lossByDepth(3:5),[0.03 0.03 0.03],'AbsTol',1e-12);
            testCase.verifyEqual(longer.envelope,[0;0.03;0.03],'AbsTol',1e-12);
        end

        function zeroLossTerminalLayersDoNotConsumeThePredictionBudget(testCase)
            [plan,c,shapes,cfg] = localBranching();
            c.steps = 1;
            c.feedback.cells(2,1,2) = 20;
            c.feedback.terminalSteps = 1;
            tooShort = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            c.feedback.terminalSteps = 2;
            enough = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.verifyFalse(tooShort.valid);
            testCase.assertTrue(enough.valid);
            testCase.verifyEqual(enough.lossByDepth,0);
            testCase.verifyEqual(enough.envelope,zeros(3,1));
            testCase.verifyEqual(enough.rank,[2 1 1 Inf]);
        end

        function areaRankingAndMinimumPeakHaveDifferentWitnesses(testCase)
            [plan,c,shapes,cfg] = localBranching();
            law = terminalSafeSet.directionalLaw(plan.root,c,shapes,cfg);
            c.feedback.cells(2,1,2) = law.threshold-0.05;
            proof = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.assertTrue(proof.valid);
            testCase.verifyEqual(proof.lossByDepth(3),0.05,'AbsTol',1e-12);
            testCase.verifyEqual(proof.envelope,[0;0.08],'AbsTol',1e-12);
        end

        function positiveLossLeafCanBypassUnusedTerminalRanks(testCase)
            [plan,c,shapes,cfg] = localBranching();
            c.steps = 2;
            c.feedback.terminalSteps = 1;
            c.feedback.cells(2,1,3) = c.feedback.cells(2,1,2);
            plan.terminal = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.assertTrue(plan.terminal.valid);
            plan.density = repmat(plan.terminal.envelope,1,2);
            state = plan.root;
            state.normalizedInnovation = 0;
            next = predictiveSafetyGeometry.ellipsoidSuffix(plan,state,0,plan.inputs);
            testCase.verifyTrue(next.terminal.neutral.valid);
            testCase.verifyEqual(next.density,[0.08 0.08],'AbsTol',1e-12);
        end

        function measuredBranchCanOnlyReduceRemainingLoss(testCase)
            [plan,c,shapes,cfg] = localBranching();
            plan.terminal = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.assertTrue(plan.terminal.valid);
            plan.density = repmat(plan.terminal.envelope,1,2);
            state = plan.root;
            state.normalizedInnovation = 0;
            next = predictiveSafetyGeometry.ellipsoidSuffix(plan,state,0,plan.inputs);
            state.x(1) = 35;
            state.normalizedInnovation = 0.5;
            leaf = predictiveSafetyGeometry.ellipsoidSuffix(next,state,0,next.inputs);
            testCase.verifyLessThan(sum(next.density,'all'),sum(plan.density(2:end,:),'all'));
            testCase.verifyEqual(leaf.density,[0 0]);
            testCase.verifyTrue(leaf.terminal.neutral.valid);
            testCase.verifyEqual(leaf.inputs,c.feedback.actions(:,3));
        end

        function allObservationsMustPassTheSameLossBudget(testCase)
            [plan,c,shapes,cfg] = localBranching();
            c.feedback.maxLoss = 0.02;
            failed = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.verifyFalse(failed.valid);
            c.feedback.maxLoss = 0.04;
            c.feedback.windows(3,1) = eps;
            missing = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.verifyFalse(missing.valid);
        end

        function deadlineKeepsAPositiveLossBranchExecutable(testCase)
            [plan,c,shapes,cfg] = localBranching();
            cfg.outputFeedback.maximumSolveSeconds = eps;
            plan.terminal = terminalSafeSet.feedbackHandoff(plan,c,shapes,cfg);
            testCase.assertTrue(plan.terminal.valid);
            plan.density = repmat(plan.terminal.envelope,1,2);
            previous = struct('kind',"ellipsoidPcbf-v1",'configuration',cfg,'contract',c, ...
                'observer',plan.root,'storedPlan',plan,'appliedInput',plan.inputs,'reference',[]);
            h = cfg.controller.sampleTime;
            fix = struct('time',h,'position',[10*h;0],'relativePosition',[25;0], ...
                'yawRate',0,'acceleration',zeros(2,1),'radarAvailable',true);
            block = struct('time',h,'samples',fix,'heldInput',plan.inputs,'kind',"jointSensorBlock-v1");
            [command,~,info,state] = collisionAvoidanceController(block,[],[],cfg,previous);
            testCase.verifyEqual(info.source,"feedbackBranch");
            testCase.verifyEqual(command,c.feedback.actions(:,1));
            testCase.verifyEqual(state.storedPlan.terminal.rank(state.storedPlan.terminal.lastCell),2);
            testCase.verifyEqual(info.pcbfValue,h*0.03,'AbsTol',1e-12);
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
    persistent table
    if isempty(table)
        table = nrmmInvariantDesign(nrmmEllipsoidConfig(0.05),[.1;.1;.1],[.03;.1;.01]);
    end
    cfg = table;
    state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;0], ...
        [0.1;0.1;0.1],[0;10;1],[0.03;0.1;0.01],cfg);
end

function frame = localFrame()
    frame = struct('time',0.05,'durations',[0.02 0.03],'position',[0.5;0], ...
        'relativePosition',[25;0],'acceleration',zeros(2),'yawRate',[0 0]);
end

function [plan,c,shapes,cfg] = localPolicyFixture()
    % Synthetic interface boxes for unit tests only. They make no claim
    % about reachable observer histories for a physical encounter.
    cfg = collisionAvoidanceControllerConfig();
    persistent prior
    if isempty(prior)
        c0 = nrmmEllipsoidConfig();
        c0.yawRateError = 0;
        c0.accelerationError = 0;
        c0.imuAccelerationMax = 0;
        rx = [.1;.1;.1];
        rz = [1e-5;1e-5;1e-5];
        c0 = nrmmInvariantDesign(c0,rx,rz);
        prior = onlineNrmmTrackingRuntime("ellipsoidInitialize",0,[25;0;0],rx,[0;10;1],rz,c0);
    end
    plan.root = prior;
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

function [plan,c,shapes,cfg] = localLayers()
    % Abstract transition fixtures for the rank and dispatch checks.
    [plan,c,shapes,cfg] = localPolicyFixture();
    c.egoSupport = 5;
    c.feedback.cells(:,:,3) = c.feedback.cells(:,:,2);
    c.feedback.actions(:,3) = [0;0];
    c.feedback.windows = [-1 1;-1 0;0 1];
    c.feedback.enclose = @localLayerImage;
    c.feedback.neutral = @localNeutralImage;
end

function [plan,c,shapes,cfg] = localBranching()
    % Synthetic observation boxes. A direct exit costs 0.08 m while the
    % two-hold route has one branch costing 0.03 m and one costing zero.
    [plan,c,shapes,cfg] = localLayers();
    plan.rootYawRate = 0;
    plan.previous = [0;0];
    plan.originalInputs = plan.inputs;
    plan.first = 1;
    plan.forecast = predictiveSafetyGeometry.ellipsoidForecast(plan.root,[0 cfg.controller.sampleTime]);
    plan.center = [25 25];
    plan.radius = [1 1];
    c.steps = 3;
    c.feedback.maxLoss = 0.1;
    law = terminalSafeSet.directionalLaw(plan.root,c,shapes,cfg);
    c.feedback.cells(:,:,4) = c.feedback.cells(:,:,1);
    c.feedback.cells(1,1,4) = law.distance-0.08;
    c.feedback.cells(2,1,2) = law.threshold-0.03;
    c.feedback.actions(:,4) = [0;0];
    c.feedback.windows(4,:) = [-1 1];
    c.feedback.enclose = @localBranchImage;
end

function image = localBranchImage(ctx,j)
    image = localLayerImage(ctx,j);
    image.box(2,1) = 20;
end

function image = localLayerImage(ctx,j)
    image.box = ctx.law.cells(:,:,1+(j>0));
    image.box(11:12,:) = repmat(ctx.law.actions(:,max(j,1)),1,2);
    image.box(3,1) = 0;
    image.rows = [0 0 0 0;0 0 0 0;2 -0.1 0.1 0.9];
end

function image = localGuardHole(ctx,j)
    image = localLayerImage(ctx,j);
    if j==0
        % At x=0 the guard is 1.8-0.9, below the entry threshold 1.
        image.rows(3,:) = [1.8 0 0 0.9];
    end
end

function leaf = localNeutralImage(ctx,j)
    leaf = [];
    if j==1,return;end
    tube = struct('speed',[0;0],'curvature',[0 0],'acceleration',[0 0], ...
        'yaw',0,'yawRadius',0);
    leaf = struct('ego',ctx.prefix.entries{end},'tube',tube,'center',30,'radius',0.1);
end
