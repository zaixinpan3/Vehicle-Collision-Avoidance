classdef tubePcbfTest < matlab.unittest.TestCase
    % Deterministic algebra and sensor-interface checks. No trajectory campaign.
    properties
        design
    end
    methods (TestClassSetup)
        function prepareFilter(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["src/config","src/estimator","src/controller"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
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
        function sharedYawCancelsTheLateralPositionColumn(testCase)
            shape = [2;1;0;0];
            yaw = [.1 .3;.1 .3];
            bank = predictiveSafetyGeometry.jointPadding([-.17;-.17],[.1;.1],yaw, ...
                shape,[0 1],zeros(2,4),0,1,[],[],[]);
            extra = bank.bounds+.2*bank.slopes(1,:)-(2*sin(.2)+cos(.2));
            testCase.verifyEqual(extra(:,1),.338972*ones(4,1),'AbsTol',1e-6);
            testCase.verifyEqual(extra(:,2),.001347*ones(4,1),'AbsTol',1e-6);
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
            c = rmfield(block.ellipsoidPrior.contract,{'egoSupport','egoSlope'});
            c.normal = [0;1];
            c.directionalHandoff = [8 4 30 0 .21];
            block.ellipsoidPrior.contract = c;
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
            first = struct('columns',7:12,'factor',e,'difference',[e e],'radius',[.01;0;0]);
            latest = struct('columns',13:18,'factor',e,'difference',[zeros(6) -e e], ...
                'radius',[.02;0;0]);
            plant = struct('difference',latest.difference,'radius',latest.radius, ...
                'columns',19:24,'error',zeros(6,1),'other',zeros(6,1),'shared',zeros(6,1));
            latest.joint = plant;
            latest.previous = first;
            row = [e(1,:) zeros(1,6) e(1,:) zeros(1,6)];
            testCase.verifyEqual(predictiveSafetyGeometry.tubeSupport(row,[6 6 6 6],latest), ...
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

        function parabolasRecoverStrictSeparationFromTheSameFourRows(testCase)
            result = predictiveSafetyGeometry.quadraticShortfall([.5 2.5 -1.5 -7.5],16);
            testCase.verifyEqual(2-result.maximum,.5,'AbsTol',1e-13);
            testCase.verifyEqual(.2*result.average,.11957057690291283,'AbsTol',1e-13);
            testCase.verifyEqual(.2*max(0,result.signed)*[1;3;3;1]/8,.2,'AbsTol',1e-13);
        end

        function verifiedScoreCanReverseTheLinearRanking(testCase)
            cfg = collisionAvoidanceControllerConfig();
            cfg.outputFeedback.clearanceMeters = 2;
            a = struct('inputs',zeros(2,1),'first',1,'density',[.5 2.5 0 0]);
            b = struct('inputs',zeros(2,1),'first',1,'density',.8*ones(1,4));
            nominal = zeros(2,1);
            testCase.verifyFalse(predictiveSafetyGeometry.ellipsoidBetter(a,b,nominal,cfg));
            a.sharp = predictiveSafetyGeometry.quadraticShortfall([.5 2.5 -1.5 -7.5],16);
            b.sharp = predictiveSafetyGeometry.quadraticShortfall(b.density,0);
            testCase.verifyTrue(predictiveSafetyGeometry.ellipsoidBetter(a,b,nominal,cfg));
        end

        function zeroCurvatureAndTangentRootsAreWellDefined(testCase)
            signed = [-1 -.5 .5 1;ones(1,4);-ones(1,4);0 1 1 0;-3 1 1 -3;0 0 0 0];
            result = predictiveSafetyGeometry.quadraticShortfall(signed,[0;0;0;16;16;16]);
            testCase.verifyEqual(result.maximum,[1;1;-1;1;1;0],'AbsTol',1e-13);
            testCase.verifyEqual(result.average,[.25;1;0;5/12;1/3;0],'AbsTol',1e-13);
        end

        function mixedCurvaturesAndFiniteDecelerationAdmitLateralTransfer(testCase)
            shapes = [2 2;1 1;0 0;0 0];
            tube = struct('speed',[10;11],'course',0,'courseRadius',.01, ...
                'acceleration',[-.1 .1],'curvature',[-.001 .001]);
            c = struct('normal',[0;1],'arcHandoff',[8 30]);
            cost = terminalSafeSet.arcHandoff(tube,shapes,c,1);
            testCase.verifyLessThan(cost+1,15);
            c.normal = [1;0];
            testCase.verifyGreaterThan(terminalSafeSet.arcHandoff(tube,shapes,c,1),30);
            tube.speed(1) = 0;
            testCase.verifyEqual(terminalSafeSet.arcHandoff(tube,shapes,c,1),Inf);
        end

        function transferEnforcesBothRangeAndLateralProjection(testCase)
            [block,cfg] = fixture(testCase.design,0);
            block.samples.relativePosition = [0;25];
            c = block.ellipsoidPrior.contract;
            c.normal = [0;1];
            c = rmfield(c,{'egoSupport','egoSlope'});
            c.arcHandoff = [8 30];
            block.ellipsoidPrior.contract = c;
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyTrue(info.certificate.terminal.valid);
            block.ellipsoidPrior.contract.arcHandoff = [8 24];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function mixedArcUsesTheKnownScheduleOnlyOnTheFirstLink(testCase)
            base = testCase.design.designInputs;
            base.curvatureMax = .001;
            base.targetAccelerationMax = .1;
            observer = nrmmContinuousDesign(base);
            [block,cfg] = fixture(observer,3);
            block.samples.relativePosition = [0;25];
            c = block.ellipsoidPrior.contract;
            c.normal = [0;1];
            c = rmfield(c,{'egoSupport','egoSlope'});
            c.arcHandoff = [8 30];
            c.tube.refineSupports = true;
            c.tube.arcPartitions = 2;
            block.ellipsoidPrior.contract = c;
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            steps = info.certificate.tube.steps;
            testCase.verifyTrue(info.certificate.terminal.valid);
            testCase.verifyNotEmpty(steps(3).link.previous);
            testCase.verifyNotEmpty(steps(3).joint);
            plan = info.certificate;
            raw = plan.tube.deficit*[1;plan.originalInputs(:)];
            testCase.verifyLessThanOrEqual(reshape(plan.sharp.signed.',[],1),raw+1e-12);
            testCase.verifyLessThan(steps(2).link.thirdBound,observer.flow.jerk);
            testCase.verifyGreaterThanOrEqual(steps(3).link.thirdBound,observer.flow.jerk);
        end

        function fixedGuideSeparatesSlewSavingsFromClearanceSavings(testCase)
            base = testCase.design.designInputs;
            base.curvatureMax = .001;
            base.targetAccelerationMax = .1;
            [block,cfg] = fixture(nrmmContinuousDesign(base),4);
            block.samples.relativePosition = [0;25];
            c = rmfield(block.ellipsoidPrior.contract,{'egoSupport','egoSlope'});
            c.normal = [0;1];
            c.arcHandoff = [8 30];
            block.ellipsoidPrior.contract = c;
            [~,~,plain] = collisionAvoidanceController(block,[],[],cfg,[]);
            block.ellipsoidPrior.contract.tube = struct('refineSupports',true,'linkDepth',3);
            [~,~,linked] = collisionAvoidanceController(block,[],[],cfg,[]);
            block.ellipsoidPrior.contract.tube.arcPartitions = 2;
            [~,~,full] = collisionAvoidanceController(block,[],[],cfg,[]);
            old = plain.certificate;
            new = full.certificate;
            testCase.verifyEqual(new.originalInputs,old.originalInputs);
            testCase.verifyEqual(new.tube.gains,old.tube.gains);
            testCase.verifyEqual([new.tube.steps.normal],[old.tube.steps.normal]);
            testCase.verifyLessThan(sum([new.tube.steps.slew],2),sum([old.tube.steps.slew],2));
            testCase.verifyLessThanOrEqual(new.sharp.signed,linked.certificate.sharp.signed+1e-12);
            delta = max(old.sharp.maximum)-max(new.sharp.maximum);
            testCase.verifyEqual(delta,1.39756e-5,'AbsTol',1e-8);
            testCase.verifyEqual([plain.area full.area plain.peak full.peak],zeros(1,4));
        end

        function offlineRowsReproduceTubeRadarContributions(testCase)
            [block,cfg] = fixture(testCase.design,2);
            [~,~,~,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = state.storedPlan;
            radar = testCase.design.flow.radar;
            tau = state.observer.tau;
            rows = predictiveSafetyGeometry.radarRows(plan,[tau 1+exp(-radar.alpha*.05)*(tau-1)]);
            last = plan.tube.steps(2);
            adverse = -last.normal.'*last.knotResponse(1:2,:);
            testCase.verifyEqual(rows{8}*kron(chol(radar.p,'lower'),eye(2)), ...
                [adverse(1:6);adverse(20:25)],'AbsTol',1e-12);
            design = nrmmContinuousDesign(testCase.design.designInputs,radar.alpha,rows);
            r = design.flow.radar;
            supports = cellfun(@(a) sum(vecnorm(a*kron(chol(r.p,'lower'),eye(2)),2,2)),rows);
            testCase.verifyEqual(r.rowRadius,max(supports),'AbsTol',1e-12);
            testCase.verifyGreaterThan(r.vertexMargin,0);
            testCase.verifyEqual(r.sampleCount,8);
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

        function oppositeEndpointErrorsRecoverThreeCentimeters(testCase)
            h = .2;
            c = 8*h^2/2;
            padding = predictiveSafetyGeometry.tubeClearance( ...
                [.12;-.12],1,zeros(2,4),zeros(2,4),c);
            gaps = .15-padding;
            old = .15-.12-c/4;
            testCase.verifyEqual(old,-.01,'AbsTol',1e-14);
            testCase.verifyEqual(gaps,[.03;.05;.05;.03],'AbsTol',1e-14);
            testCase.verifyEqual(max(0,.02-gaps),zeros(4,1),'AbsTol',1e-14);
        end

        function scalarVertexIsClippedToTheHold(testCase)
            gap = @predictiveSafetyGeometry.scalarHoldGap;
            testCase.verifyEqual(gap(.03,[.03 .11 .19 .6],.16), ...
                [-.01 .02 .03 .03],'AbsTol',1e-14);
            testCase.verifyEqual(gap(.19,.03,0),.03,'AbsTol',1e-14);
        end

        function cornerIdentitySurvivesAChangeOfSupportingVertex(testCase)
            shape = [2;1;.3;-.1];
            [~,~,left] = predictiveSafetyGeometry.rotationSupport(shape,0,0,[1 0]);
            [~,~,right] = predictiveSafetyGeometry.rotationSupport(shape,pi,0,[1 0]);
            pad = predictiveSafetyGeometry.tubeClearance(zeros(2,1),1, ...
                [left;right],zeros(2,4),0);
            testCase.verifyEqual(pad,[2.3;1.15;.85;1.7],'AbsTol',1e-13);
        end

        function projectedAccelerationUsesTheWholeTurnAndKeepsItsSign(testCase)
            tube = struct('speed',[19 19.7;21 21.8],'curvature',[.009 .011], ...
                'acceleration',[1.4 1.6],'course',[0 .1],'courseRadius',[.02 .0377]);
            [ceiling,spin] = predictiveSafetyGeometry.targetAccelerationCeiling(tube,1,[0;-1]);
            testCase.verifyLessThan(ceiling,-2.99);
            testCase.verifyEqual(ceiling,1.6*sin(.02)-.009*19^2*cos(.02),'AbsTol',1e-12);
            testCase.verifyEqual(spin,.011*1.6+(.011*21.8)^2,'AbsTol',1e-13);
            tube.courseRadius(:) = pi;
            full = predictiveSafetyGeometry.targetAccelerationCeiling(tube,1,[0;-1]);
            testCase.verifyEqual(full,hypot(1.6,.011*21.8^2),'AbsTol',1e-12);
        end

        function everySubsetHasItsOwnAreaFace(testCase)
            signs = 2*(dec2bin(0:15,4)-'0')-1;
            deficits = signs.*[1 2 3 4];
            faces = predictiveSafetyGeometry.tubeAreaRows(reshape(deficits.',[],1));
            [cost,active] = max(reshape(faces,16,[]),[],1);
            testCase.verifyEqual(sort(active),1:16);
            testCase.verifyEqual(cost.',max(0,deficits)*[1;3;3;1]/8,'AbsTol',1e-14);
        end

        function scoringWeightsTheInteriorNodesThreeTimesAsMuch(testCase)
            cfg = collisionAvoidanceControllerConfig();
            left = struct('inputs',zeros(2,1),'density',[.02 0 0 .02]);
            right = struct('inputs',zeros(2,1),'density',[0 .02 0 0]);
            testCase.verifyTrue(predictiveSafetyGeometry.ellipsoidBetter(left,right,zeros(2,1),cfg));
            testCase.verifyFalse(predictiveSafetyGeometry.ellipsoidBetter(right,left,zeros(2,1),cfg));
        end

        function causalLinkCancelsACommonReadoutAndFallsBackOnLooseBounds(testCase)
            link = struct('columns',7:12,'factor',eye(6),'difference',[eye(6) eye(6)], ...
                'radius',[.01;.02;.03]);
            row = [3 4 0 0 0 0];
            rows = [row row;row -row];
            margin = predictiveSafetyGeometry.tubeSupport(rows,[6 6],link);
            testCase.verifyEqual(margin,[.05;10],'AbsTol',1e-13);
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

        function optionalLinkUsesCompletedHoldsOnly(testCase)
            [block,cfg] = fixture(testCase.design,4);
            [~,~,base] = collisionAvoidanceController(block,[],[],cfg,[]);
            block.ellipsoidPrior.contract.tube.refineSupports = true;
            [~,~,tight] = collisionAvoidanceController(block,[],[],cfg,[]);
            p = tight.certificate.tube;
            testCase.verifyEmpty(p.steps(1).link);
            testCase.verifyNotEmpty(p.steps(2).link);
            testCase.verifyLessThanOrEqual(p.deficit(:,1),base.certificate.tube.deficit(:,1)+1e-12);
            testCase.verifyGreaterThanOrEqual(p.limit+1e-12,base.certificate.tube.limit);
            testCase.verifyEqual(p.hard,base.certificate.tube.hard,'AbsTol',1e-13);
        end

        function neutralAdvanceIncludesOnlyTheElapsedTransient(testCase)
            reserve = @terminalSafeSet.straightReserve;
            testCase.verifyEqual(reserve(-2,0,1,2),0,'AbsTol',1e-13);
            testCase.verifyEqual(reserve(0,0,1,2),1,'AbsTol',1e-13);
            testCase.verifyEqual(reserve(-1,0,1,2),.5*(1-log(2)),'AbsTol',1e-13);
            testCase.verifyEqual(reserve(1,0,1,2),Inf);
            testCase.verifyEqual(reserve(1,1,0,1),.5,'AbsTol',1e-13);
            % For positive closing speed the total reserve can exceed the
            % lateral transient. Choose b so the maximum occurs at t=1.
            b = 1-1.6*exp(-2);
            testCase.verifyEqual(reserve(b,1,.8,2),b-.5+.8*(1-exp(-2)),'AbsTol',1e-13);
        end

        function neutralContractMustCoverTheInitialFootprintBeforeDecay(testCase)
            [block,cfg] = fixture(testCase.design,0);
            [~,~,base] = collisionAvoidanceController(block,[],[],cfg,[]);
            block.ellipsoidPrior.contract.egoTransient = [1 2];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
            block.ellipsoidPrior.contract.egoSupport = 3.65;
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyTrue(info.certificate.terminal.valid);
            testCase.verifyEqual(info.certificate.terminal.padding, ...
                base.certificate.terminal.padding,'AbsTol',1e-12);
        end

        function turningTerminalUsesCornerCirclesWithoutChargingTheFootprintTwice(testCase)
            c = struct('normal',[1;0],'egoSupport',4,'egoSlope',0);
            shapes = [2 2;1 1;0 0;0 0];
            tube = struct('speed',[10;10],'curvature',[.1 .1],'acceleration',[0 0], ...
                'yaw',-pi/2-.1,'yawRadius',0,'course',-pi/2,'courseRadius',0);
            [~,~,cost] = terminalSafeSet.tubeNeutralPlane(tube,shapes,c);
            vertices = exp(1i*tube.yaw)*[2+1i,2-1i,-2+1i,-2-1i];
            testCase.verifyEqual(cost,4-10+max(abs(vertices-10)),'AbsTol',1e-12);
            tube.curvature = [0 .1];
            [~,~,unresolved] = terminalSafeSet.tubeNeutralPlane(tube,shapes,c);
            testCase.verifyEqual(unresolved,Inf);
        end

        function condensedTrialScoresFourNodesAndUsesOneSlackPerHold(testCase)
            [block,cfg] = fixture(testCase.design,4);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            cfg.outputFeedback.clearanceMeters = 20.4;
            [~,prefix,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            p = state.storedPlan;
            xi = reshape(max(0,p.tube.deficit*[1;p.originalInputs(:)]),4,[]).';
            testCase.verifyEqual(info.solver,"casadiIpoptTubePcbf");
            testCase.verifyEqual(numel(split(info.status," / ")),3);
            testCase.verifyFalse(contains(info.status,"solver error"));
            testCase.verifySize(prefix,[2 1]);
            testCase.verifySize(p.tube.deficit,[16 9]);
            testCase.verifyEqual(p.density,xi,'AbsTol',1e-12);
            testCase.verifyGreaterThan(info.area,0);
            testCase.verifyEqual(info.area,.05*sum(p.sharp.average),'AbsTol',1e-12);
            testCase.verifyLessThanOrEqual(info.area,.05*sum(xi*[1;3;3;1])/8+1e-12);
            testCase.verifyEqual(info.peak,max([0;p.sharp.maximum]),'AbsTol',1e-12);
            testCase.verifyLessThanOrEqual(info.peak,p.peakCap);
            testCase.verifyEqual(p.peakCap,20.4-.75*(20.4-p.peakWitness),'AbsTol',1e-12);
            testCase.verifyLessThanOrEqual(p.tube.hard*p.originalInputs(:),p.tube.limit);
            testCase.verifyTrue(p.terminal.valid);
            step = p.tube.steps;
            testCase.verifyEqual(step(1).yaw(1,:),[0 0],'AbsTol',1e-14);
            testCase.verifyEqual(step(2).yaw(1,:),step(1).yaw(2,:),'AbsTol',1e-14);
            testCase.verifyLessThan(diff(step(1).yaw(2,:)),.01);
            testCase.verifyLessThan(sum(step(3).slew),sum(step(3).inputMargin+step(2).inputMargin));
        end

        function twentyHoldsUseFortyOneThenSixtyVariables(testCase)
            [block,cfg] = fixture(testCase.design,20);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            [~,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(state.storedPlan.programSizes,[41 60 60]);
            testCase.verifySize(state.storedPlan.tube.deficit,[80 41]);
            testCase.verifyEqual(numel(split(info.status," / ")),3);
            testCase.verifyFalse(contains(info.status,"solver error"));
            testCase.verifyTrue(state.storedPlan.terminal.valid);
        end

        function deadlineRetainsTheMeasuredCorrectionAndFrame(testCase)
            [block,cfg] = fixture(testCase.design,3);
            cfg.outputFeedback.clearanceMeters = 20.25;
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
            testCase.verifyEqual(second.storedPlan.density,plan.density(2:end,:));
            testCase.verifyEqual(second.storedPlan.tube,plan.tube);
            testCase.verifyEqual(second.storedPlan.first,2);
            testCase.verifyEqual(second.storedPlan.gyroAngle,2.5e-6,'AbsTol',1e-14);
            testCase.verifyEqual(second.storedPlan.sharp,plan.sharp);
            spent = .05*plan.sharp.average(1);
            testCase.verifyGreaterThan(spent,0);
            testCase.verifyEqual(second.pcbfValue+spent,first.pcbfValue,'AbsTol',1e-12);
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
            testCase.verifyEmpty(third.storedPlan.density);
        end

        function immediateTransferChecksCurrentCover(testCase)
            [block,cfg] = fixture(testCase.design,0);
            [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(info.source,"terminal");
            testCase.verifyEqual(u,zeros(2,1));
            testCase.verifyEmpty(state.storedPlan.density);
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
        'normal',[1;0],'terminalDomain',[-.2 .2;8 12;-1 1;-1 1], ...
        'egoSupport',2.65,'egoSlope',11);
    prior = struct('contract',c,'s',5,'a',0,'b',10,'q',1, ...
        'rs',.001,'ra',.001,'rb',.001,'rq',.001);
    sample = struct('time',.05,'position',[.5;0],'relativePosition',[25;0], ...
        'acceleration',[0;0],'yawRate',0,'radarAvailable',true);
    block = struct('kind',"jointSensorBlock-v1",'time',sample.time, ...
        'heldInput',[0;0],'samples',sample,'ellipsoidPrior',prior);
end

function block = following(block,input)
    block = rmfield(block,'ellipsoidPrior');
    block.time = .1;
    block.heldInput = input;
    block.samples.time = block.time;
    block.samples.position = [1;0];
    block.samples.relativePosition = [25.25;0];
    block.samples.yawRate = .00005;
end
