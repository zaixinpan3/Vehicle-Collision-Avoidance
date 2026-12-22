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
            old = h.nextBound(h.node<8);
            updated = h.shiftScore(h.node>1);
            testCase.verifyLessThanOrEqual(updated,old+1e-10);
            testCase.verifyTrue(any(updated<old-1e-5));
            testCase.verifyLessThanOrEqual(h.score(h.node>1),old+1e-9);
            testCase.verifyEqual(max(h.nextBound(h.node==8)),0);
        end

        function ablationReportsAdmissionAndPositiveConcessions(testCase)
            a = testCase.summary;
            testCase.verifyEqual(height(a),40);
            testCase.verifyLessThan(max(a.egoOnly(a.ego)),0);
            testCase.verifyEqual(a.holds(a.ego),a.holds(~a.ego));
            testCase.verifyEqual(nnz(a.holds>0),24);
            testCase.verifyEqual(height(testCase.holds),192);
            testCase.verifyEqual(nnz(a.score>0),8);
            testCase.verifyLessThanOrEqual(max(a.score),.2);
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
            testCase.verifyLessThanOrEqual(next.plan.score,first.plan.nextBound+c.resolution);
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
            testCase.verifyLessThanOrEqual(next.info.shiftScore,first.plan.nextBound+c.resolution);
        end

        function zeroReserveNeedsOnlyOneQp(testCase)
            c = retainedPcbfConfig();
            c.target = c.floor;
            request = struct('design',c,'index',1,'held',testCase.tube.input,'previousState',[], ...
                'readout',[0;0;0;10;0;0],'observer',[-6;-15;0;1e-7], ...
                'normals',-ones(c.steps+1,1),'proposal',testCase.tube.input);
            out = solvePredictiveControl("retained",request);
            testCase.verifyTrue(out.admitted);
            testCase.verifyFalse(isfield(out.info,'lpFlag'));
            testCase.verifyEqual(out.plan.score,0);
        end
    end
end
