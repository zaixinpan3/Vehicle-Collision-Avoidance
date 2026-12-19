classdef tubePcbfTest < matlab.unittest.TestCase
    % Deterministic algebra and sensor-interface checks. No trajectory campaign.
    properties
        design
    end
    methods (TestClassSetup)
        function prepareFilter(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["src/config","src/estimator","src/controller","scripts"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            originalPath = path;
            testCase.addTeardown(@path,originalPath);
            setupJointNlpSolver;
            b = nrmmEllipsoidConfig();
            b.positionError = 1e-4;
            b.radarError = 1e-4;
            b.accelerationError = 1e-4;
            b.yawRateError = 1e-4;
            b.imuAccelerationMax = 5;
            b.curvatureMax = 0;
            b.targetAccelerationMax = 0;
            testCase.design = nrmmContinuousDesign(b);
        end
    end
    methods (Test)
        function warmupDiscardsTheDirectionalAdmission(testCase)
            [block,cfg] = fixture(testCase.design,0);
            prep = prepareCollisionAvoidanceController(block,[],cfg);
            testCase.verifyEqual(prep.solver,"casadiIpoptTubePcbf");
            testCase.verifyEqual(prep.discardedCommandCount,1);
        end

        function sharedYawCancelsTheLateralPositionColumn(testCase)
            shape = [2;1;0;0];
            [padding,slope] = predictiveSafetyGeometry.nodePadding(-.17,.1,[.1 .3], ...
                shape,[0 1],0,.2,1,[],[],[]);
            extra = padding+.2*slope-(2*sin(.2)+cos(.2));
            testCase.verifyEqual(slope,1.7,'AbsTol',1e-12);
            testCase.verifyEqual(extra,.001347,'AbsTol',1e-6);
            % Negative slope and multiple revolutions require the last maximizer.
            b = predictiveSafetyGeometry.cornerIntercept(shape,[0 1],[.1 .3]+4*pi,1.7);
            testCase.verifyEqual(max(b)+1.7*4*pi,max( ...
                predictiveSafetyGeometry.cornerIntercept(shape,[0 1],[.1 .3],1.7)),'AbsTol',1e-12);
            wide = predictiveSafetyGeometry.cornerIntercept(shape,[0 1],[0 6*pi],-1);
            theta = linspace(0,6*pi,5001).';
            testCase.verifyGreaterThanOrEqual(max(wide)+1e-12, ...
                max(2*abs(sin(theta))+abs(cos(theta))+theta));
        end

        function sixRowsCoverBothTurnSignsAndTheStraightLimit(testCase)
            tube = struct('speed',[10;11],'course',0,'courseRadius',2*asin(.005), ...
                'curvature',[-.001 .001]);
            shapes = [1 1;0 0;0 0;0 0];
            c = struct('normal',[0;1],'directionalHandoff',[8 2 30 0 .02], ...
                'terminalDomain',[-.02 .02]);
            [axes,loss] = terminalSafeSet.directionalHandoff(tube,shapes,c,1);
            testCase.verifySize(axes,[2 6]);
            threshold = max((loss+1)./axes(2,:).');
            testCase.verifyEqual(ceil(1000*threshold),4714);
            tube.curvature = [0 0];
            tube.courseRadius = 0;
            c.directionalHandoff(5) = 0;
            c.terminalDomain = [0 0];
            [axes,loss] = terminalSafeSet.directionalHandoff(tube,shapes,c,1);
            testCase.verifyEqual((loss+1)./axes(2,:).',4*ones(6,1),'AbsTol',1e-13);
            tube.courseRadius = pi/2;
            testCase.verifyEmpty(terminalSafeSet.directionalHandoff(tube,shapes,c,1));
        end

        function directionalEntryStillChecksRangeAndYaw(testCase)
            [block,cfg] = fixture(testCase.design,0);
            block.samples.relativePosition = [0;25];
            block.ellipsoidPrior.contract.directionalHandoff(3) = 30;
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifySize(info.certificate.terminal.axes,[2 6]);
            block.ellipsoidPrior.contract.directionalHandoff(3) = 24;
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
            block.ellipsoidPrior.contract.directionalHandoff = [8 4 30 0 .19];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function backwardSweepKeepsTheSameReadoutAtTwoLinks(testCase)
            e = eye(6);
            plant = struct('difference',[e e],'radius',[.01;0;0], ...
                'columns',19:24,'error',zeros(6,1),'other',zeros(6,1),'shared',zeros(6,1));
            first = struct('columns',7:12,'factor',e,'joint',plant,'previous',[]);
            plant.difference = [zeros(6) -e e];
            plant.radius = [.02;0;0];
            plant.columns = 25:30;
            latest = struct('columns',13:18,'factor',e,'joint',plant);
            latest.previous = first;
            row = [e(1,:) zeros(1,6) e(1,:) zeros(1,12)];
            testCase.verifyEqual(predictiveSafetyGeometry.tubeSupport(row,[6 6 6 6 6],latest), ...
                .03,'AbsTol',1e-14);
        end

        function commonJerkEntersTheMeasuredLookaheadAtFourthOrder(testCase)
            gain = [6;12;8];
            radius = @predictiveSafetyGeometry.sharedResponse;
            long = radius(gain,0,.1,1);
            short = radius(gain,0,.05,1);
            testCase.verifyGreaterThanOrEqual(sum(long(4:5)),.0681e-3-1e-7);
            testCase.verifyLessThan(sum(long(4:5)),.0001);
            testCase.verifyEqual(sum(long(4:5))/sum(short(4:5)),16,'AbsTol',2);
            testCase.verifyGreaterThan(sum(long(1:2)),.005);
        end

        function arcRemainderContainsSignedTurnAndSpeedErrors(testCase)
            t = .75;
            center = .05-.1i;
            half = [.015;.03];
            [map,error] = predictiveSafetyGeometry.arcMap(t,center,half);
            z = center+half(1)*[-1 1 -1 1]+1i*half(2)*[1 1 -1 -1];
            u = 1+real(z)*t;
            phase = imag(z)*t.*(1+real(z)*t/2);
            exact = [(exp(1i*phase)-1)./(1i*imag(z));u.*exp(1i*phase); ...
                (real(z)+1i*imag(z).*u.^2).*exp(1i*phase)];
            testCase.verifyLessThanOrEqual(max(abs(exact-map),[],2),error+1e-13);
            testCase.verifyEqual(predictiveSafetyGeometry.arcMap(t,0,[0;0]),[t;1;0]);
        end

        function sharedArcUsesOneVelocityForBothHolds(testCase)
            % Two opposite coefficients on the same integrated displacement.
            arc = struct('initial',blkdiag(eye(6),zeros(1,0),eye(3)), ...
                'z',0,'half',[0;0],'w',10,'a',0,'vmax',20, ...
                'map',[0;1;0;1;1;0;2;1;0],'error',zeros(9,1));
            item = struct('columns',10:15,'phi',eye(6),'other',zeros(6,1),'error',ones(6,1));
            arc.plants{1} = item;
            item.columns = 16:21;
            arc.plants{2} = item;
            row = zeros(1,21);
            row([10 16]) = [1 -1];
            widths = [6 2 ones(1,13)];
            testCase.verifyEqual(predictiveSafetyGeometry.arcSupport(row,widths,arc),0);
            row(16) = 1;
            testCase.verifyEqual(predictiveSafetyGeometry.arcSupport(row,widths,arc),24);
        end

        function strictNodeSeparationTakesPriorityAtEquality(testCase)
            cfg = collisionAvoidanceControllerConfig();
            d = cfg.outputFeedback.clearanceMeters;
            strict = struct('first',1,'shortfall',d*[.75;.75],'inputs',zeros(2,2));
            touching = struct('first',1,'shortfall',[d;0],'inputs',zeros(2,2));
            better = @predictiveSafetyGeometry.ellipsoidBetter;
            testCase.verifyTrue(better(strict,touching,zeros(2,2),cfg));
            testCase.verifyFalse(better(touching,strict,zeros(2,2),cfg));
        end

        function summationCountsEachNodeOnce(testCase)
            cfg = collisionAvoidanceControllerConfig();
            d = cfg.outputFeedback.clearanceMeters;
            first = struct('first',1,'shortfall',d*[.6;0;0],'inputs',zeros(2,3));
            last = struct('first',1,'shortfall',d*[0;0;.6],'inputs',zeros(2,3));
            better = @predictiveSafetyGeometry.ellipsoidBetter;
            testCase.verifyFalse(better(first,last,zeros(2,3),cfg));
            testCase.verifyFalse(better(last,first,zeros(2,3),cfg));
            last.shortfall = d*[.25;.25;0];
            testCase.verifyTrue(better(last,first,zeros(2,3),cfg));
        end

        function retiredContractsAreRejected(testCase)
            [block,cfg] = fixture(testCase.design,0);
            for name = ["arcHandoff","egoSupport","egoSlope","egoTransient","feedback"]
                old = block;
                old.ellipsoidPrior.contract.(name) = 0;
                testCase.verifyError(@() collisionAvoidanceController(old,[],[],cfg,[]),'tubePcbf:contract');
            end
            for name = ["refineSupports","linkDepth","arcPartitions"]
                old = block;
                old.ellipsoidPrior.contract.tube.(name) = 0;
                testCase.verifyError(@() collisionAvoidanceController(old,[],[],cfg,[]),'tubePcbf:contract');
            end
            block.ellipsoidPrior.contract = rmfield(block.ellipsoidPrior.contract,'directionalHandoff');
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]),'tubePcbf:contract');
        end

        function noLongitudinalFallbackOrLegacySuffix(testCase)
            [block,cfg] = fixture(testCase.design,0);
            block.samples.relativePosition = [25;0];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
            old = struct('kind',"tubePcbf-v2");
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
            old = struct('kind',"ellipsoidPcbf-v1");
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
        end

        function mixedArcUsesTheKnownScheduleOnlyOnTheFirstLink(testCase)
            base = testCase.design.designInputs;
            base.curvatureMax = .001;
            base.targetAccelerationMax = .1;
            observer = nrmmContinuousDesign(base);
            [block,cfg] = fixture(observer,3);
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            steps = info.certificate.tube.steps;
            testCase.verifyTrue(info.certificate.terminal.valid);
            testCase.verifyNotEmpty(steps(3).link.previous);
            testCase.verifyTrue(isfinite(steps(3).yawSlope));
            plan = info.certificate;
            raw = plan.tube.deficit*[1;plan.originalInputs(:)];
            testCase.verifyEqual(plan.shortfall,max(0,raw),'AbsTol',1e-12);
            testCase.verifyEqual(steps(2).link.driftDifference,0);
            testCase.verifyGreaterThan(steps(3).link.driftDifference,0);
        end

        function offlineRowsReproduceTubeRadarContributions(testCase)
            [block,cfg] = fixture(testCase.design,3);
            [~,~,~,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = state.storedPlan;
            radar = testCase.design.flow.radar;
            tau = 1+exp(-radar.alpha*.05*(0:2))*(state.observer.tau-1);
            rows = predictiveSafetyGeometry.radarRows(plan,tau);
            testCase.verifySize(rows,[3 1]);
            step = plan.tube.steps;
            testCase.verifyEqual(rows{1},-sqrt(tau(1))*[step(1).normal.' zeros(1,4)],'AbsTol',1e-12);
            response = step(2).knotResponse;
            adverse = step(3).yawSlope*response(7,:)-step(3).normal.'*response(1:2,:);
            testCase.verifyEqual(rows{3}*kron(chol(radar.p,'lower'),eye(2)), ...
                [adverse(1:6);adverse(20:25)],'AbsTol',1e-12);
            design = nrmmContinuousDesign(testCase.design.designInputs,radar.alpha,rows);
            r = design.flow.radar;
            supports = cellfun(@(a) sum(vecnorm(a*kron(chol(r.p,'lower'),eye(2)),2,2)),rows);
            testCase.verifyEqual(r.rowRadius,max(supports),'AbsTol',1e-12);
            testCase.verifyGreaterThan(r.vertexMargin,0);
            testCase.verifyEqual(r.sampleCount,3);
            baseline = cellfun(@(a) sum(vecnorm(a*kron(chol(radar.p,'lower'),eye(2)),2,2)),rows);
            testCase.verifyLessThanOrEqual(r.rowRadius,max(baseline)+1e-7);
        end

        function commonColumnsCancelBeforeTakingSupport(testCase)
            previous = [3 4 0;1 2 0];
            current = [3 4 1;2 2 -1];
            margin = predictiveSafetyGeometry.tubeSupport(current-previous,[2 1]);
            testCase.verifyEqual(margin,[1;2]);
            testCase.verifyEqual(predictiveSafetyGeometry.tubeSupport(current,[2 1]), ...
                [6;1+sqrt(8)],'AbsTol',1e-13);
        end

        function radarShapePreservesCrossTerms(testCase)
            shape = [2 -.2 .01;-.2 .4 -.04;.01 -.04 .1];
            factor = kron(chol(shape,'lower'),eye(2));
            l = [1 -.3 .06];
            row = kron(l,[.6 .8]);
            testCase.verifyEqual(predictiveSafetyGeometry.tubeSupport(row*factor,6), ...
                sqrt(l*shape*l.'),'AbsTol',1e-13);
        end

        function nodeBoundCoversPositionAndYawWithOneError(testCase)
            shape = [2;1;.5;-.1];
            n = [0 1];
            [padding,slope] = predictiveSafetyGeometry.nodePadding(-.2,.15,[0 .4], ...
                shape,n,.9,.2,1,[],[],[]);
            e = linspace(-1,1,101);
            theta = .2+.15*e;
            actual = -.2*e+2.5*sin(theta)+.9*cos(theta)+.9;
            testCase.verifyLessThanOrEqual(actual,.2*slope+padding+1e-12);
        end

        function oneHoldScoresOnlyTheInitialNode(testCase)
            [block,cfg] = fixture(testCase.design,1);
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = info.certificate;
            testCase.verifySize(plan.tube.deficit,[1 3]);
            testCase.verifyEqual(plan.tube.deficit(1,2:3),[0 0]);
            testCase.verifyEqual(info.pcbfValue,0);
            testCase.verifyTrue(plan.terminal.valid);
            testCase.verifyFalse(isfield(plan,'sharp'));
            testCase.verifyFalse(isfield(plan.tube,'blend'));
        end

        function velocitySupportUsesThePairedHeadingCenterAndSignedRow(testCase)
            state = struct('zE',[0;10],'z',[0;0;1],'cPsi',0,'egoTau',1, ...
                'egoBound',1,'translationScale',1,'velocityRadius',2.1,'headingRadius',.2);
            state.cfg.flow.ego.p = .01*eye(2);
            rows = [zeros(2,6),[2.1 0;-2.1 0]];
            margin = predictiveSafetyGeometry.adverseSupport(rows,[6 2],[],state);
            testCase.verifyEqual(margin,[.1;.3],'AbsTol',1e-13);
            % With an offset heading cue, every feasible velocity remains covered.
            state.cPsi = 8*exp(.03i);
            theta = linspace(-.2,.2,201);
            allowed = sqrt(.01*(1-8*abs(exp(1i*theta)-exp(.03i)).^2));
            actual = [1;-1]*(10*cos(theta)-10)+allowed;
            joint = predictiveSafetyGeometry.adverseSupport(rows,[6 2],[],state);
            testCase.verifyGreaterThanOrEqual(joint+1e-13,max(actual,[],2));
            testCase.verifyLessThanOrEqual(joint,margin+1e-13);
        end

        function radarLinkUsesCompletedHoldsOnly(testCase)
            [block,cfg] = fixture(testCase.design,4);
            [~,~,tight] = collisionAvoidanceController(block,[],[],cfg,[]);
            p = tight.certificate.tube;
            testCase.verifyEmpty(p.steps(1).link);
            testCase.verifyNotEmpty(p.steps(2).link);
            testCase.verifyNotEmpty(p.steps(4).link.previous.previous);
            testCase.verifyTrue(all(isfinite([p.steps.yawSlope])));
        end

        function condensedTrialUsesOneDeficitPerControlNode(testCase)
            [block,cfg] = fixture(testCase.design,4);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            [~,prefix,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            p = state.storedPlan;
            xi = max(0,p.tube.deficit*[1;p.originalInputs(:)]);
            testCase.verifyEqual(info.solver,"casadiIpoptTubePcbf");
            testCase.verifyEqual(numel(split(info.status," / ")),3);
            testCase.verifyFalse(contains(info.status,"solver error"));
            testCase.verifySize(prefix,[2 1]);
            testCase.verifySize(p.tube.deficit,[4 9]);
            testCase.verifyEqual(p.tube.deficit(:,8:9),zeros(4,2));
            testCase.verifyEqual(p.shortfall,xi,'AbsTol',1e-12);
            testCase.verifyEqual(info.shortfallSum,sum(xi),'AbsTol',1e-12);
            testCase.verifyEqual(info.peak,max(xi),'AbsTol',1e-12);
            testCase.verifyTrue(info.nodeSeparationCertified);
            testCase.verifyTrue(info.nodeClearanceCertified);
            testCase.verifyLessThanOrEqual(info.peak,p.peakCap);
            testCase.verifyEqual(p.peakCap,cfg.outputFeedback.clearanceMeters-.75*(cfg.outputFeedback.clearanceMeters-p.peakWitness),'AbsTol',1e-12);
            testCase.verifyLessThanOrEqual(p.tube.hard*p.originalInputs(:),p.tube.limit);
            testCase.verifyTrue(p.terminal.valid);
            step = p.tube.steps;
            testCase.verifyEqual(step(1).yaw,[0 0],'AbsTol',1e-14);
            testCase.verifyLessThan(diff(step(2).yaw),.01);
            testCase.verifyLessThan(sum(step(3).slew),sum(step(3).inputMargin+step(2).inputMargin));
        end

        function twentyHoldsUseFortyOneThenSixtyVariables(testCase)
            [block,cfg] = fixture(testCase.design,20);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            [~,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(state.storedPlan.programSizes,[41 60 60]);
            testCase.verifySize(state.storedPlan.tube.deficit,[20 41]);
            testCase.verifyEqual(numel(split(info.status," / ")),3);
            testCase.verifyFalse(contains(info.status,"solver error"));
            testCase.verifyTrue(state.storedPlan.terminal.valid);
        end

        function deadlineRetainsTheMeasuredCorrectionAndFrame(testCase)
            [block,cfg] = fixture(testCase.design,3);
            [u,~,~,first] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = first.storedPlan;
            block = following(block,u);
            [u,~,info,second] = collisionAvoidanceController(block,[],[],cfg,first);
            measured = exp(1i*.05*block.samples.yawRate)*second.observer.x;
            y = reshape([real(measured).';imag(measured).'],[],1);
            correction = plan.gains(:,:,2)*(y-plan.nominal(1:6,2));
            testCase.verifyEqual(info.source,"suffix");
            testCase.verifyGreaterThan(norm(correction),1e-12);
            testCase.verifyEqual(u,plan.originalInputs(:,2)+correction,'AbsTol',1e-13);
            testCase.verifyEqual(second.storedPlan.shortfall,plan.shortfall);
            testCase.verifyEqual(second.storedPlan.tube,plan.tube);
            testCase.verifyEqual(second.storedPlan.first,2);
            testCase.verifyEqual(second.storedPlan.gyroAngle,2.5e-6,'AbsTol',1e-14);
            testCase.verifyEqual(second.pcbfValue+plan.shortfall(1),first.pcbfValue,'AbsTol',1e-12);
        end

        function positiveInitialShortfallIsSpentAtTheNextNode(testCase)
            [block,cfg] = crossingFixture(testCase.design,3.41);
            [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyGreaterThan(info.peak,0);
            testCase.verifyTrue(info.nodeSeparationCertified);
            testCase.verifyFalse(info.nodeClearanceCertified);
            testCase.verifyEqual(info.shortfallSum,state.storedPlan.shortfall(1));
            testCase.verifyEqual(info.pcbfValue,info.shortfallSum);
            block = following(block,u);
            block.samples.relativePosition = [-3.91;.75];
            [~,~,next] = collisionAvoidanceController(block,[],[],cfg,state);
            testCase.verifyEqual(next.source,"suffix");
            testCase.verifyTrue(next.nodeClearanceCertified);
            testCase.verifyEqual(next.pcbfValue,0);
        end

        function recoveryDoesNotClaimSeparation(testCase)
            [block,cfg] = crossingFixture(testCase.design,3.25);
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            d = cfg.outputFeedback.clearanceMeters;
            testCase.verifyGreaterThanOrEqual(info.peak,d);
            testCase.verifyFalse(info.nodeSeparationCertified);
            testCase.verifyFalse(info.nodeClearanceCertified);
            testCase.verifyEqual(info.pcbfValue,info.shortfallSum+cfg.controller.maximumHorizonSteps*d);
        end

        function shiftDeletesExactlyOneNonzeroShortfall(testCase)
            plan = struct('first',1,'shortfall',[.5;.1;.2]);
            [total,peak] = predictiveSafetyGeometry.planCost(plan);
            plan.first = 2;
            [left,remainingPeak] = predictiveSafetyGeometry.planCost(plan);
            testCase.verifyEqual(total-left,.5,'AbsTol',1e-12);
            testCase.verifyEqual([peak remainingPeak],[.5 .2]);
            plan.first = 4;
            [total,peak] = predictiveSafetyGeometry.planCost(plan);
            testCase.verifyEqual([total peak],[0 0]);
        end

        function transferNeedsNoExtraFixAndRetainsTheNeutralLaw(testCase)
            [block,cfg] = fixture(testCase.design,1);
            [u,~,~,first] = collisionAvoidanceController(block,[],[],cfg,[]);
            block = struct('kind',block.kind,'time',.10,'heldInput',u);
            [u,~,info,second] = collisionAvoidanceController(block,[],[],cfg,first);
            testCase.verifyEqual(info.source,"terminalNeutral");
            testCase.verifyEqual(u,first.storedPlan.terminal.input);
            block.time = .15;
            block.heldInput = u;
            [again,~,~,third] = collisionAvoidanceController(block,[],[],cfg,second);
            testCase.verifyEqual(again,u);
            testCase.verifyEqual(third.pcbfValue,0);
            testCase.verifyEqual(third.storedPlan.first,2);
            testCase.verifyEqual(info.shortfallSum,0);
            testCase.verifyTrue(info.nodeClearanceCertified);
        end

        function immediateTransferChecksCurrentCover(testCase)
            [block,cfg] = fixture(testCase.design,0);
            [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(info.source,"terminal");
            testCase.verifyEqual(u,zeros(2,1));
            testCase.verifySize(state.storedPlan.shortfall,[0 1]);
            testCase.verifyEqual(info.shortfallSum,0);
            testCase.verifyTrue(info.nodeSeparationCertified);
            testCase.verifyTrue(state.storedPlan.terminal.valid);
        end

        function terminalSlewIsHardEvenForImmediateTransfer(testCase)
            [block,cfg] = fixture(testCase.design,0);
            cfg.outputFeedback.steeringRateMaximum = .1;
            block.heldInput = [.1;0];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function largeGapCannotCompensateForMissedTerminalBox(testCase)
            [block,cfg] = fixture(testCase.design,2);
            block.ellipsoidPrior.contract.terminalDomain(2,:) = [4 5];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function freshGainCannotActOnAnUnmodeledReadout(testCase)
            [block,cfg] = fixture(testCase.design,2);
            block.ellipsoidPrior.contract.tube.gains = ones(2,6,2);
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'tubePcbf:gain');
        end
    end
end

function [block,cfg] = fixture(observer,steps)
    cfg = collisionAvoidanceControllerConfig();
    cfg.outputFeedback.initializationSolveSeconds = eps;
    cfg.outputFeedback.maximumSolveSeconds = eps;
    cfg.outputFeedback.noiseBounds = 1e-4*ones(4,1);
    cfg.referenceSpeed = 10;
    c = struct('observer',observer,'steps',steps,'parameterRadius',zeros(4,1), ...
        'normal',[0;1],'terminalDomain',[-.2 .2;8 12;-1 1;-1 1], ...
        'directionalHandoff',[8 4 40 0 .21]);
    prior = struct('contract',c,'s',5,'a',0,'b',10,'q',1, ...
        'rs',.001,'ra',.001,'rb',.001,'rq',.001);
    sample = struct('time',.05,'position',[.5;0],'relativePosition',[0;25], ...
        'acceleration',[0;0],'yawRate',0,'radarAvailable',true);
    block = struct('kind',"jointSensorBlock-v1",'time',sample.time, ...
        'heldInput',[0;0],'samples',sample,'ellipsoidPrior',prior);
end

function [block,cfg] = crossingFixture(observer,distanceMeters)
    [block,cfg] = fixture(observer,12);
    block.ellipsoidPrior.contract.normal = [-1;0];
    block.ellipsoidPrior.s = -10+15i;
    block.samples.relativePosition = [-distanceMeters;0];
end

function block = following(block,input)
    block = rmfield(block,'ellipsoidPrior');
    block.time = .1;
    block.heldInput = input;
    block.samples.time = block.time;
    block.samples.position = [1;0];
    block.samples.relativePosition = [.25;25];
    block.samples.yawRate = .00005;
end
