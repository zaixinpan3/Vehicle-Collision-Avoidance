classdef retainedPcbfTest < matlab.unittest.TestCase
    properties
        tube
    end

    methods (TestClassSetup)
        function replayFixedDesign(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','config')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','estimator')));
            [~,~,testCase.tube] = verifyRetainedPcbf();
        end
    end

    methods (Test)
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
