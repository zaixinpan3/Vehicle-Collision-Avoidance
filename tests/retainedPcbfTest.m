classdef retainedPcbfTest < matlab.unittest.TestCase
    properties
        summary
        holds
        tube
    end

    methods (TestClassSetup)
        function replayFixedDesign(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','config')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','estimator')));
            [testCase.summary,testCase.holds,testCase.tube] = verifyRetainedPcbf();
        end
    end

    methods (Test)
        function bothRecoveredGainsCertifyDissipation(testCase)
            r = testCase.tube.observer.relative;
            e = testCase.tube.observer.ego;
            testCase.verifyEqual(r.w*r.gain,[1;0;0],'AbsTol',1e-11);
            testCase.verifyEqual(e.w*e.gain,[1;0],'AbsTol',1e-11);
            testCase.verifyGreaterThan(min(eig(physicalLmi(r))),0);
            testCase.verifyGreaterThan(min(eig(physicalLmi(e))),0);
            testCase.verifyGreaterThan(min(eig(r.w)),0);
            testCase.verifyGreaterThan(min(eig(e.w)),0);
        end

        function forecastSupportsUseTheInitialErrorBudget(testCase)
            c = retainedPcbfConfig();
            r = c.observer.relative;
            b = [0;c.noise(2);c.jerk]+c.noise(3)*[c.range;c.relativeSpeed;c.targetAcceleration];
            initial = [c.noise(4);c.relativeSpeed;c.targetAcceleration];
            steady = (c.noise(4)^2+r.penalty.'*b.^2)/r.rate;
            level = steady+exp(-r.rate*c.historySeconds)*max(0,initial.'*abs(r.w)*initial-steady);
            u = linspace(0,c.steps*c.h,201).';
            rows = [ones(size(u)) u u.^2/2;c.h*[zeros(size(u)) ones(size(u)) u]];
            radius = sqrt(level*sum((rows*r.p).*rows,2));
            testCase.verifyLessThanOrEqual(max(radius),r.designRadius+1e-12);
            testCase.verifyLessThan(r.designRadius,.0038);
            testCase.verifyLessThan(max(testCase.summary.handoffRadius),r.designRadius);
        end

        function gyroRotationPreservesTheInnovationCredit(testCase)
            c = retainedPcbfConfig();
            r = c.observer.relative;
            % Under exact sensing and zero jerk, common rotation cancels
            % and the squared innovation appears with coefficient -1.
            truth = [12+4i;3-2i;.1i];
            x = truth-[.01i;.03;-.05i];
            error = truth-x;
            level = real(error'*r.w*error);
            zero = retainedMotionObserver.derivative([x;level],0,truth(1),0,0,c);
            turn = retainedMotionObserver.derivative([x;level],0,truth(1),0,.6,c);
            residual = r.chain*truth-.6i*truth-turn(1:3);
            energyRate = 2*real(error'*r.w*residual);
            expected = -real(error'*(diag([1 0 0])-r.chain.'*r.w-r.w*r.chain)*error);
            testCase.verifyEqual(energyRate,expected-abs(error(1))^2,'AbsTol',1e-13);
            testCase.verifyEqual(turn(4),zero(4),'AbsTol',1e-14);
            testCase.verifyLessThanOrEqual(energyRate,turn(4));
        end

        function radiusCurvatureCoversTheEntireHold(testCase)
            c = retainedPcbfConfig();
            u = linspace(0,c.steps*c.h,201).';
            row = [ones(size(u)) u u.^2/2];
            speed = [zeros(size(u)) ones(size(u)) u];
            p = c.observer.relative.p;
            radius = sqrt(sum((row*p).*row,2));
            slope = sum((speed*p).*row,2)./radius;
            second = (sum((speed*p).*speed,2)+row*p(:,3)-slope.^2)./radius+c.jerk*u;
            f = retainedMotionObserver.project([0;0;0;1],zeros(6,1),1,u.',c);
            testCase.verifyGreaterThan(f.curvature,0);
            testCase.verifyLessThanOrEqual(f.curvature.',second+1e-10);
        end

        function stationaryHeadingEstimateDoesNotEraseRange(testCase)
            a = testCase.summary;
            row = a(a.trial=="lead30" & a.ego & ~a.disturbed,:);
            testCase.verifyLessThanOrEqual(row.egoOnly,-30);
            testCase.verifyGreaterThan(row.direct,29.99);
            % A full coast cannot be certified against arbitrary slowdown.
            testCase.verifyEqual(row.holds,0);
        end

        function optionalBoundCanImproveBothReadouts(testCase)
            c = retainedPcbfConfig();
            c.useEgo = true;
            % Perfect prior alignment and a readout heading error.
            state = [10;2;0;0;0;10;0;0;1;0];
            readout = [0;0;c.readout(3);10;0;0];
            fused = retainedMotionObserver.project(state,readout,[1;1i],[0 .2],c);
            c.useEgo = false;
            direct = retainedMotionObserver.project(state(1:4),readout,[1;1i],[0 .2],c);
            testCase.verifyGreaterThanOrEqual(fused.position,direct.position);
            testCase.verifyGreaterThanOrEqual(fused.velocity,direct.velocity);
            testCase.verifyGreaterThan(fused.position(2,2),direct.position(2,2));
            testCase.verifyEqual(fused.velocity(1,:),12-c.jerk*[0 .2].^2/2,'AbsTol',1e-12);
        end

        function envelopeKeepsCrossingsAndPhysicalChord(testCase)
            lines = [1 0;0 1;0 1;-.1 .9];
            [knots,active] = predictiveSafetyGeometry.certificateEnvelope(lines);
            testCase.verifyEqual(knots,[0 1;.5 .5;1 1],'AbsTol',1e-12);
            % Mixed endpoint bounds are admissible only with the physical loss.
            [better,active] = predictiveSafetyGeometry.certificateEnvelope([active;.9 .9]);
            testCase.verifyEqual(better,[0 1;.1 .9;.9 .9;1 1],'AbsTol',1e-12);
            testCase.verifySize(active,[3 2]);
        end

        function fixedSetCoversReadoutAndPropagatesEveryFace(testCase)
            c = retainedPcbfConfig();
            t = testCase.tube;
            g = t.map(:,7:8);
            f = t.map(:,1:6)+g*t.gain;
            testCase.verifyLessThan(norm(g.'*t.metric*f),1e-10);
            testCase.verifyLessThan(t.contraction,1);
            testCase.verifyLessThanOrEqual(abs(t.faces)*c.readout,t.room);
            rows = 1:6*c.tubeDepth;
            noise = abs(t.faces(rows,:)*g*t.gain)*c.readout+abs(t.faces(rows,:))*t.disturbance;
            tail = abs(t.faces(rows(end-5:end),:)*f)*t.radius;
            testCase.verifyLessThanOrEqual([t.room(7:numel(rows));tail]+noise,t.room(rows)+1e-12);
        end

        function widerReadoutIncreasesFeedbackMargin(testCase)
            c = retainedPcbfConfig();
            c.readout = 2*c.readout;
            wider = predictiveSafetyGeometry.fixedTube(c);
            testCase.verifyGreaterThan(wider.correction,testCase.tube.correction);
            testCase.verifyLessThan(wider.correction,c.inputWidth);
            c.readout = 2*c.readout;
            testCase.verifyError(@() predictiveSafetyGeometry.fixedTube(c),'retainedPcbf:tube');
        end

        function fixedClockAndShiftedPointSurviveNewData(testCase)
            h = testCase.holds;
            testCase.verifyLessThanOrEqual(max(h.shiftResidual),1e-9);
            testCase.verifyLessThanOrEqual(max(h.qpResidual),1e-9);
            testCase.verifyLessThanOrEqual(max(h.tubeRatio),1);
            testCase.verifyGreaterThanOrEqual(min(h.sampleGap-h.certificate),-1e-9);
            old = h.tailClearance(h.node<8);
            updated = h.shiftClearance(h.node>1);
            testCase.verifyGreaterThanOrEqual(updated,old-1e-10);
            testCase.verifyTrue(any(updated>old+1e-5));
            testCase.verifyGreaterThan(h.clearance,0);
            testCase.verifyGreaterThanOrEqual(h.tailClearance,h.clearance);
            testCase.verifyGreaterThanOrEqual(h.certificate,h.clearance-1e-10);
        end

        function ablationAdmitsSmallPositiveGaps(testCase)
            a = testCase.summary;
            testCase.verifyEqual(height(a),40);
            testCase.verifyLessThan(max(a.egoOnly(a.ego & ~a.disturbed)),0);
            testCase.verifyGreaterThan(min(a.egoOnly(a.ego & a.disturbed)),0);
            testCase.verifyEqual(a.holds(a.ego),a.holds(~a.ego));
            testCase.verifyEqual(nnz(a.holds>0),32);
            testCase.verifyEqual(height(testCase.holds),256);
            testCase.verifyGreaterThan(testCase.holds.qpFlag,0);
            testCase.verifyTrue(all(testCase.holds.status=="numericallyFeasible"));
            small = a.clearance(a.trial=="crossNear");
            testCase.verifyGreaterThan(small,0);
            testCase.verifyLessThan(small,.01);
            testCase.verifyTrue(all(isnan(a.clearance(a.holds==0))));
        end

        function interruptedQpKeepsVerifiedPolicy(testCase)
            c = retainedPcbfConfig();
            c.qpIterations = 1;
            request = struct('design',c,'index',1,'held',testCase.tube.input,'previousState',[], ...
                'readout',[0;0;0;10;0;0],'observer',[-6;-15;0;1e-7], ...
                'normals',-ones(c.steps+1,1),'proposal',[.04;-.1]);
            first = solvePredictiveControl("retained",request);
            testCase.assertTrue(first.admitted);
            request.previousState = first.state;
            request.index = 2;
            request.readout(1) = .5;
            request.observer(1) = -6.75;
            request.held = first.command;
            next = solvePredictiveControl("retained",request);
            testCase.verifyEqual(next.info.status,"retained");
            testCase.verifyEqual(next.plan.nominal,first.plan.nominal(:,2:end),'AbsTol',1e-10);
            testCase.verifyEqual(next.plan.controls,first.plan.controls(:,2:end),'AbsTol',1e-10);
            testCase.verifyLessThanOrEqual(next.info.residual,c.resolution);
            testCase.verifyGreaterThanOrEqual(next.plan.clearance,first.plan.tailClearance-c.resolution);
        end

        function weakerForecastCannotErasePriorCertificates(testCase)
            c = retainedPcbfConfig();
            request = struct('design',c,'index',1,'held',testCase.tube.input,'previousState',[], ...
                'readout',[0;0;0;10;0;0],'observer',[-6;-15;0;1e-7], ...
                'normals',-ones(c.steps+1,1),'proposal',testCase.tube.input);
            first = solvePredictiveControl("retained",request);
            testCase.assertTrue(first.admitted);
            request.previousState = first.state;
            request.index = 2;
            request.held = first.command;
            request.readout(1) = .5;
            % Inflate a valid level until the new projection cannot even
            % certify a positive range. The first forecast still applies.
            request.observer = [-6.75;-15;0;100];
            fresh = retainedMotionObserver.project(request.observer,request.readout,-1,0,c);
            testCase.verifyLessThan(fresh.position,0);
            next = solvePredictiveControl("retained",request);
            testCase.assertTrue(next.admitted);
            testCase.verifyEqual(next.state.terminal,first.state.terminal);
            testCase.verifyEqual(next.state.pair(2:end,:),first.state.pair(2:end,:));
            testCase.verifyEqual(next.state.knots{2},first.state.knots{2},'AbsTol',1e-12);
            testCase.verifyGreaterThanOrEqual(next.info.shiftClearance,first.plan.tailClearance-c.resolution);
        end

        function safeRequestPassesOneQpAndContactIsRejected(testCase)
            c = retainedPcbfConfig();
            request = struct('design',c,'index',1,'held',testCase.tube.input,'previousState',[], ...
                'readout',[0;0;0;10;0;0],'observer',[-6;-15;0;1e-7], ...
                'normals',-ones(c.steps+1,1),'proposal',testCase.tube.input);
            out = solvePredictiveControl("retained",request);
            testCase.verifyTrue(out.admitted);
            testCase.verifyFalse(isfield(out.info,'lpFlag'));
            testCase.verifyGreaterThan(out.plan.clearance,0);
            testCase.verifyEqual(out.command,request.proposal,'AbsTol',1e-8);
            % In this aligned example every gap shifts by cos(epsYaw)
            % times the change in rear range. Keep less than the tolerance
            % used for the operating rows, in metres.
            step = (out.plan.clearance-c.resolution/10)/cos(c.readout(3));
            request.observer(1) = request.observer(1)+step;
            tiny = solvePredictiveControl("retained",request);
            testCase.assertTrue(tiny.admitted);
            testCase.verifyGreaterThan(tiny.plan.clearance,0);
            testCase.verifyLessThan(tiny.plan.clearance,c.resolution);
            % The two aligned, centered rectangles just touch at admission.
            request.observer(1) = -(c.cfg.vehicle.length+c.cfg.target.defaultLength)/2;
            contact = solvePredictiveControl("retained",request);
            testCase.verifyFalse(contact.admitted);
            testCase.verifyEmpty(contact.command);
            request.observer(1) = request.observer(1)+.01;
            overlap = solvePredictiveControl("retained",request);
            testCase.verifyFalse(overlap.admitted);
            testCase.verifyEmpty(overlap.command);
        end
    end
end

function block = physicalLmi(design)
    w = design.w;
    h = eye(size(w,1),1);
    residual = h*h.'-design.chain.'*w-w*design.chain-design.rate*w;
    block = [residual w;w diag(design.penalty)];
end
