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
        function preparationNeedsNoEgoVelocityOrHeadingPrior(testCase)
            [block,cfg] = fixture(testCase.design,0);
            frame = block.samples;
            frame.startPosition = frame.position;
            frame.startTime = -.95;
            frame.durations = 1;
            frame.acceleration = [2;0];
            block.samples.acceleration = frame.acceleration;
            prior = rmfield(block.ellipsoidPrior,{'b','q','rb','rq'});
            prior.preparation = frame;
            prior.s = 15;
            prior.contract.terminalDomain(2,:) = [.95 1.05];
            block.ellipsoidPrior = prior;
            [~,~,~,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(state.observer.headingRadius,2);
            testCase.verifyEqual(state.observer.zE(2),0);
            testCase.verifyEqual(state.observer.u(2),1,'AbsTol',1e-12);
            block.samples.position(1) = 5;
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]),'ellipsoidPcbf:prior');
        end

        function warmupDiscardsTheDirectionalAdmission(testCase)
            [block,cfg] = fixture(testCase.design,0);
            prep = prepareCollisionAvoidanceController(block,[],cfg);
            testCase.verifyEqual(prep.solver,"casadiIpoptTubePcbf");
            testCase.verifyEqual(prep.discardedCommandCount,1);
        end

        function sharedYawCancelsTheLateralPositionColumn(testCase)
            shape = [2;1;0;0];
            [padding,slope] = predictiveSafetyGeometry.nodePadding(-.17,.1,[.1 .3], ...
                shape,[0 1],.2,1,[]);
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

        function sweptDistanceCoversEitherTurnAndTheStraightLimit(testCase)
            tube = struct('speed',[10;11],'course',0,'courseRadius',.01, ...
                'curvature',[-.001 .001]);
            shapes = [1 1;0 0;0 0;0 0];
            c = struct('directionalHandoff',[8 2 30 0 .02],'terminalDomain',[-.02 .02]);
            gap = terminalSafeSet.sweptGap(tube,shapes,c,15i);
            testCase.verifyGreaterThan(gap,11);
            for k = [-.001 -.0005 0 .0005 .001]
                for angle = [-.01 0 .01]
                    x = 15i-linspace(0,8,100).*(1+1i*tan(.02));
                    if k==0
                        distance = abs(imag(x*exp(-1i*angle)));
                    else
                        distance = abs(abs(x+1i*exp(1i*angle)/k)-1/abs(k));
                    end
                    testCase.verifyLessThanOrEqual(gap,min(distance)-3);
                end
            end
            testCase.verifyLessThanOrEqual(terminalSafeSet.sweptGap(tube,shapes,c,25),0);
            tube.curvature = [0 0];
            testCase.verifyEqual(terminalSafeSet.sweptGap(tube,shapes,c,25),14,'AbsTol',1e-12);
            tube.courseRadius = pi/2;
            testCase.verifyEqual(terminalSafeSet.sweptGap(tube,shapes,c,25),-Inf);
        end

        function directionalEntryStillChecksRangeAndYaw(testCase)
            [block,cfg] = fixture(testCase.design,0);
            block.samples.relativePosition = [0;25];
            block.ellipsoidPrior.contract.directionalHandoff(3) = 30;
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifySize(info.certificate.terminal.faces,[4 2]);
            block.ellipsoidPrior.contract.directionalHandoff(3) = 24;
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
            block.ellipsoidPrior.contract.directionalHandoff = [8 4 30 0 .19];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function wholeBoxKernelCoversFrozenDisplacements(testCase)
            t = [0 .05 .75 2];
            v = 12-3i;
            w = 8+2i;
            rho = 4+5i;
            b = (.7-.4i)*t.^2;
            for z0 = [0 .12 -.1i .05+.2i]
                box = [real(z0);imag(z0)]+[.015;.03]*[-1 1];
                [h,r] = nrmmTargetParameters.moment(box,t,0);
                for z = z0+[0 .015+.03i .015-.03i -.015+.03i -.015-.03i]
                    dist = t.*(1+real(z)*t/2);
                    if imag(z)~=0,dist = expm1(1i*imag(z)*dist)/(1i*imag(z));end
                    exact = rho+w*dist-(t*v+b);
                    predicted = rho+t*(w-v)+h*(z*w)-b;
                    testCase.verifyLessThanOrEqual(abs(exact-predicted),r*abs(z*w)+1e-12);
                end
            end
        end

        function positivePeakDecreasesEvenWhenCurrentShortfallIsZero(testCase)
            cfg = collisionAvoidanceControllerConfig();
            d = cfg.outputFeedback.clearanceMeters;
            n = cfg.controller.maximumHorizonSteps;
            score = @predictiveSafetyGeometry.planScore;
            for peak = d*[0 .5 1 2]
                plan = struct('first',1,'shortfall',[0;peak;peak]);
                before = score(plan,cfg);
                plan.first = 2;
                after = score(plan,cfg);
                testCase.verifyEqual(before-after,peak,'AbsTol',1e-12);
                testCase.verifyLessThanOrEqual(after,(1-1/(2*n))*before+1e-12);
                testCase.verifyEqual(before<n*d,peak<d);
            end
        end

        function smallerPeakCanLoseToAShorterSuffix(testCase)
            cfg = collisionAvoidanceControllerConfig();
            d = cfg.outputFeedback.clearanceMeters;
            suffix = struct('first',3,'shortfall',d*[0;0;.8],'inputs',zeros(2,1));
            fresh = struct('first',1,'shortfall',d*[.3;0;0],'inputs',zeros(2,3));
            testCase.verifyFalse(predictiveSafetyGeometry.ellipsoidBetter(fresh,suffix,zeros(2,3),cfg));
            fresh.shortfall(1) = d*.2;
            testCase.verifyTrue(predictiveSafetyGeometry.ellipsoidBetter(fresh,suffix,zeros(2,3),cfg));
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

        function peakOutranksSmallerSum(testCase)
            cfg = collisionAvoidanceControllerConfig();
            d = cfg.outputFeedback.clearanceMeters;
            first = struct('first',1,'shortfall',d*[.6;0;0],'inputs',zeros(2,3));
            last = struct('first',1,'shortfall',d*[0;0;.6],'inputs',zeros(2,3));
            better = @predictiveSafetyGeometry.ellipsoidBetter;
            testCase.verifyFalse(better(first,last,zeros(2,3),cfg));
            testCase.verifyFalse(better(last,first,zeros(2,3),cfg));
            last.shortfall = d*[.4;.4;0];
            testCase.verifyTrue(better(last,first,zeros(2,3),cfg));
        end

        function retiredContractsAreRejected(testCase)
            [block,cfg] = fixture(testCase.design,0);
            for name = ["arcHandoff","egoSupport","egoSlope","egoTransient","feedback"]
                old = block;
                old.ellipsoidPrior.contract.(name) = 0;
                testCase.verifyError(@() collisionAvoidanceController(old,[],[],cfg,[]),'tubePcbf:contract');
            end
            for name = ["refineSupports","linkDepth","arcPartitions","fraction"]
                old = block;
                old.ellipsoidPrior.contract.tube.(name) = 0;
                testCase.verifyError(@() collisionAvoidanceController(old,[],[],cfg,[]),'tubePcbf:contract');
            end
            block.ellipsoidPrior.contract = rmfield(block.ellipsoidPrior.contract,'directionalHandoff');
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]),'tubePcbf:contract');
        end

        function forwardRayAdmitsLongitudinalClearanceAndRejectsLegacySuffix(testCase)
            [block,cfg] = fixture(testCase.design,0);
            block.samples.relativePosition = [25;0];
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyGreaterThan(info.certificate.terminal.gap,10);
            block.samples.relativePosition = [-25;0];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
            old = struct('kind',"tubePcbf-v3");
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
            old = struct('kind',"tubePcbf-v2");
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
            old = struct('kind',"ellipsoidPcbf-v1");
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
        end

        function mixedArcReplaysOneBoundPerNode(testCase)
            base = testCase.design.designInputs;
            base.curvatureMax = .001;
            base.targetAccelerationMax = .1;
            observer = nrmmContinuousDesign(base);
            [block,cfg] = fixture(observer,3);
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            steps = info.certificate.tube.steps;
            testCase.verifyTrue(info.certificate.terminal.valid);
            testCase.verifyFalse(isfield(steps,'link'));
            testCase.verifyTrue(isfinite(steps(3).yawSlope));
            plan = info.certificate;
            raw = plan.tube.deficit*[1;plan.originalInputs(:)];
            testCase.verifyEqual(plan.shortfall,max(0,raw),'AbsTol',1e-12);
            testCase.verifyTrue(all(isfinite([steps.targetBound])));
            testCase.verifySize(plan.nominal,[8 4]);
        end

        function offlineRowsReproduceTubeRadarContributions(testCase)
            [block,cfg] = fixture(testCase.design,3);
            [~,~,~,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = state.storedPlan;
            radar = testCase.design.flow.radar;
            tau = state.observer.tau;
            rows = predictiveSafetyGeometry.radarRows(plan,tau);
            testCase.verifySize(rows,[3 1]);
            step = plan.tube.steps;
            testCase.verifyEqual(rows{1},-sqrt(tau)*[step(1).normal.' zeros(1,4)],'AbsTol',1e-12);
            for i = 1:3
                l = step(i).kernel;
                testCase.verifyEqual(norm(rows{i}*kron(chol(radar.p,'lower'),eye(2))), ...
                    sqrt(real(l*state.observer.p*l')),'AbsTol',1e-12);
            end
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
                shape,n,.2,1,[]);
            e = linspace(-1,1,101);
            theta = .2+.15*e;
            actual = -.2*e+2.5*sin(theta)+.9*cos(theta);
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
            rows = [2.1 0;-2.1 0];
            margin = predictiveSafetyGeometry.adverseSupport(rows,2,state);
            testCase.verifyEqual(margin,[.1;.3],'AbsTol',1e-13);
            % With an offset heading cue, every feasible velocity remains covered.
            state.cPsi = 8*exp(.03i);
            theta = linspace(-.2,.2,201);
            allowed = sqrt(.01*(1-8*abs(exp(1i*theta)-exp(.03i)).^2));
            actual = [1;-1]*(10*cos(theta)-10)+allowed;
            joint = predictiveSafetyGeometry.adverseSupport(rows,2,state);
            testCase.verifyGreaterThanOrEqual(joint+1e-13,max(actual,[],2));
            testCase.verifyLessThanOrEqual(joint,margin+1e-13);
        end

        function condensedTrialUsesOneDeficitPerControlNode(testCase)
            [block,cfg] = fixture(testCase.design,4);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            [~,prefix,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            p = state.storedPlan;
            xi = max(0,p.tube.deficit*[1;p.originalInputs(:)]);
            testCase.verifyEqual(info.solver,"casadiIpoptTubePcbf");
            testCase.verifyEqual(numel(split(info.status," / ")),1);
            testCase.verifyFalse(contains(info.status,"solver error"));
            testCase.verifySize(prefix,[2 4]);
            testCase.verifySize(p.tube.deficit,[4 9]);
            testCase.verifyEqual(p.tube.deficit(:,8:9),zeros(4,2));
            testCase.verifyEqual(p.shortfall,xi,'AbsTol',1e-12);
            testCase.verifyEqual(info.shortfallSum,sum(xi),'AbsTol',1e-12);
            testCase.verifyEqual(info.peak,max(xi),'AbsTol',1e-12);
            testCase.verifyTrue(info.nodeSeparationCertified);
            testCase.verifyTrue(info.nodeClearanceCertified);
            testCase.verifyFalse(isfield(p,'peakCap'));
            testCase.verifyEqual(p.programSizes,9);
            testCase.verifyLessThanOrEqual(p.tube.hard*p.originalInputs(:),p.tube.limit);
            testCase.verifyTrue(p.terminal.valid);
            step = p.tube.steps;
            testCase.verifyEqual(step(1).yaw,[0 0],'AbsTol',1e-14);
            testCase.verifyLessThan(diff(step(2).yaw),.01);
            testCase.verifyEqual(p.tube.widths,[2 1 ones(1,32)]);
        end

        function projectedGapsCoverAnIndependentBicycleRollout(testCase)
            [block,cfg] = fixture(testCase.design,8);
            block.samples.relativePosition = [10;20];
            [~,u,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = info.certificate;
            gap = cfg.outputFeedback.clearanceMeters-plan.tube.deficit*[1;u(:)];
            shape = [cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset(:)];
            obstacle = [cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
            x = [0;0;0;10;0;0];
            for j = 1:8
                target = [10+15*cfg.controller.sampleTime*(j-1);20;0];
                actual = predictiveSafetyGeometry.rectangleNumeric(x(1:3),shape,target,obstacle);
                testCase.verifyLessThanOrEqual(gap(j),actual+1e-10);
                x = nonlinearBicycleModel.sample(x,u(:,j),cfg);
            end
            testCase.verifyEqual(info.remainingSteps,8);
        end

        function twentyHoldsUseOneFortyOneVariableLp(testCase)
            [block,cfg] = fixture(testCase.design,20);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            [~,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(state.storedPlan.programSizes,41);
            testCase.verifySize(state.storedPlan.tube.deficit,[20 41]);
            testCase.verifyEqual(numel(split(info.status," / ")),1);
            testCase.verifyFalse(contains(info.status,"solver error"));
            testCase.verifyTrue(state.storedPlan.terminal.valid);
        end

        function deadlineExecutesTheOriginalSuffixDespiteNewReadings(testCase)
            [block,cfg] = fixture(testCase.design,3);
            [u,~,~,first] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = first.storedPlan;
            block = following(block,u);
            [u,~,info,second] = collisionAvoidanceController(block,[],[],cfg,first);
            testCase.verifyEqual(info.source,"suffix");
            testCase.verifyNotEqual(second.observer.x,first.observer.x);
            testCase.verifyEqual(u,plan.originalInputs(:,2));
            testCase.verifyEqual(second.storedPlan.inputs,plan.originalInputs(:,2:end));
            testCase.verifyEqual(second.storedPlan.shortfall,plan.shortfall);
            testCase.verifyEqual(second.storedPlan.tube,plan.tube);
            testCase.verifyEqual(second.storedPlan.first,2);
            testCase.verifyEqual(info.remainingSteps,2);
            testCase.verifyLessThanOrEqual(second.pcbfValue+max(plan.shortfall),first.pcbfValue+1e-12);
        end

        function positiveInitialShortfallIsSpentAtTheNextNode(testCase)
            [block,cfg] = crossingFixture(testCase.design,3.41);
            [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyGreaterThan(info.peak,0);
            testCase.verifyTrue(info.nodeSeparationCertified);
            testCase.verifyFalse(info.nodeClearanceCertified);
            testCase.verifyEqual(info.shortfallSum,state.storedPlan.shortfall(1));
            testCase.verifyEqual(info.pcbfValue,12*info.peak);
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
            testCase.verifyEqual(info.pcbfValue,12*info.peak+cfg.controller.maximumHorizonSteps*d);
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
            testCase.verifyEqual(info.remainingSteps,0);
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
                'tubePcbf:contract');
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
